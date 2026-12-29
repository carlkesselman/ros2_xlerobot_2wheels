#!/usr/bin/env python3
"""The robot's skills as ROS 2 actions with one result contract (ADR-0006).

  ros2 launch xlerobot_skills skills.launch.py
  ros2 action send_goal /skills/look_at xlerobot_skill_msgs/action/LookAt "{named_position: head_look_down}" --feedback

Actions under /skills: navigate_to, look_at, detect, move_arm, approach, touch, grasp, place. Every motion checks the operator presence
heartbeat (/mcp_presence_ok) and the safety supervisor's /e_stop while it runs: either one stops it, e-stops the servo
bus it uses and returns SAFETY_STOP. A cancel returns PREEMPTED. Two motions on one servo bus (or two base motions)
at once are refused.
"""
import math
import threading
import time

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration as DurationMsg
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import DynamicJointState
from geometry_msgs.msg import Point, PointStamped, Pose, PoseStamped, TwistStamped
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import (
    AllowedCollisionEntry,
    CollisionObject,
    PlanningOptions,
    PlanningScene,
    PlanningSceneComponents,
    RobotState,
)
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene, GetPositionFK, GetPositionIK, GetStateValidity
from nav2_msgs.action import DriveOnHeading, NavigateToPose, Spin
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, JointState
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import Bool, String
from std_srvs.srv import Empty, SetBool
from tf2_ros import Buffer, TransformListener
from trajectory_msgs.msg import JointTrajectoryPoint
from vision_msgs.msg import Detection3DArray
from xlerobot_object_perception.srv import DetectObjects, LocateInWrist
from xlerobot_skill_msgs.action import Align, Approach, Detect, Grasp, LookAt, MoveArm, NavigateTo, Place, Touch
from xlerobot_skill_msgs.msg import SkillResult

from . import geometry as geo
from . import motion

R = SkillResult
HEAD_JOINTS = ["head_pan_joint", "head_tilt_joint"]
HEAD_SPEED = 0.8              # rad/s for head moves sent straight to the head controller
BASE_FRAME = "base_footprint"


class SkillError(Exception):
    def __init__(self, code, message):
        super().__init__(message)
        self.code, self.message = code, message


class SkillServer(Node):
    def __init__(self):
        super().__init__("skill_server")
        P = self.declare_parameter
        self.positions_file = P("positions_file", "").value or motion.default_store("saved_positions.yaml")
        self.waypoints_file = P("waypoints_file", "").value or motion.default_store("saved_waypoints.yaml")
        self.camera_frame = P("head_camera_frame", "").value
        self.camera_frame_fallback = P("head_camera_frame_fallback", "head_camera_optical_frame").value
        self.look_tol = math.radians(float(P("look_at_tolerance_deg", 2.0).value))
        self.approach_height = float(P("approach_height_m", 0.05).value)
        self.gate = float(P("association_gate_m", 0.05).value)
        self.nav_timeout = float(P("nav_timeout_s", 120.0).value)
        self.arm_timeout = float(P("arm_timeout_s", 60.0).value)
        self.default_scaling = float(P("default_scaling", 1.0).value)
        self.table_box = bool(P("table_box", True).value)
        self.table_margin = float(P("table_margin_m", 0.025).value)
        self.table_min_x = float(P("table_box_min_x", 0.20).value)
        self.correct_tol = float(P("tip_correction_tolerance_m", 0.005).value)
        self.correct_steps = int(P("tip_correction_steps", 2).value)
        self.max_tip_error = float(P("max_tip_error_m", 0.015).value)
        self.correct_max_jump = float(P("tip_correction_max_joint_change", 0.5).value)
        self.camera_up_roll = {a: float(P(f"camera_up_wrist_roll_{a}", 1.5708).value) for a in ("left", "right")}
        self.roll_tol = float(P("camera_up_tolerance", 0.6).value)
        self.touch_step = float(P("touch_step_m", 0.003).value)
        self.touch_travel = float(P("touch_max_travel_m", 0.025).value)
        self.touch_early = float(P("touch_early_margin_m", 0.015).value)
        self.touch_late = float(P("touch_late_margin_m", 0.018).value)
        self.touch_settle = float(P("touch_settle_s", 0.25).value)
        self.stall_lag = float(P("touch_stall_lag_m", 0.003).value)
        self.stall_move = float(P("touch_stall_move_m", 0.0017).value)
        self.load_jump = float(P("touch_load_jump", 0.2).value)
        self.align_tol = float(P("align_tolerance_m", 0.002).value)
        self.align_steps = int(P("align_max_steps", 4).value)
        self.align_frames = int(P("align_frames", 3).value)
        self.align_view = float(P("align_view_offset_m", 0.02).value)
        self.align_min_height = float(P("align_min_height_m", 0.01).value)
        self.align_final = bool(P("align_check_over", True).value)
        self.gripper_open = float(P("gripper_open", -0.7).value)
        self.loads = {}
        self.tip = {a: [float(v) for v in P(f"tip_offset_{a}", [0.0, 0.0, 0.0]).value] for a in ("left", "right")}
        # grasp and place (see _grasp_offset for the jaw geometry)
        self.fixed_jaw_x = {a: float(P(f"grasp_fixed_jaw_x_{a}", 0.008).value) for a in ("left", "right")}
        self.grip_open = float(P("grasp_open_rad", -0.6).value)
        self.grip_close = float(P("grasp_close_rad", 0.35).value)
        self.grip_holding_max = float(P("grasp_holding_max_rad", 0.15).value)
        self.grasp_gap = float(P("grasp_side_gap_m", 0.004).value)
        self.grasp_tip_clear = float(P("grasp_tip_clear_m", 0.008).value)
        self.grasp_depth = float(P("grasp_max_depth_m", 0.035).value)
        self.grasp_pre = float(P("grasp_pre_height_m", 0.08).value)
        self.grasp_lift = float(P("grasp_lift_m", 0.08).value)
        self.grasp_size = float(P("grasp_default_size_m", 0.028).value)
        self.max_lean = math.radians(float(P("grasp_max_lean_deg", 25.0).value))
        self.place_inset = float(P("place_inset_m", 0.05).value)
        self.place_gap = float(P("place_gap_m", 0.004).value)
        self.places = {}
        for loc in P("place_locations", ["basket"]).value:
            for a in ("left", "right"):
                self.places[(loc, a)] = [float(v) for v in P(f"place_{loc}_{a}", [0.0, 0.0, 0.0]).value]
        self._chains = {}

        self.joints = {}
        self.presence_ok = False
        self.estop_active = False
        self.urdf = None
        self.head = None
        self.resources = {}               # bus or "base" -> skill name holding it
        self.res_lock = threading.Lock()

        state = MutuallyExclusiveCallbackGroup()
        self.cb = ReentrantCallbackGroup()
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Bool, "/mcp_presence_ok", lambda m: setattr(self, "presence_ok", m.data), 10, callback_group=state)
        self.create_subscription(Bool, "/e_stop", lambda m: setattr(self, "estop_active", m.data), 10, callback_group=state)
        self.create_subscription(String, "/robot_description", self._on_urdf, latched, callback_group=state)
        self._camera_sub = None
        if not self.camera_frame:
            self._camera_sub = self.create_subscription(CameraInfo, "/cameras/head/camera_info", self._on_camera_info,
                                                        qos_profile_sensor_data, callback_group=state)
        # Joint states and TF arrive at about 100 Hz each, which costs a Python node a lot of CPU: they are followed
        # only while a skill runs (see _follow).
        self.tf = Buffer()
        self._state_group = state
        self._followers = 0
        self._follow_lock = threading.Lock()
        self._joint_sub = self._tf_listener = None
        self._joint_time = 0.0

        self.move_group = ActionClient(self, MoveGroup, "/move_action", callback_group=self.cb)
        self.execute = ActionClient(self, ExecuteTrajectory, "/execute_trajectory", callback_group=self.cb)
        self.validity = self.create_client(GetStateValidity, "/check_state_validity", callback_group=self.cb)
        self.ik = self.create_client(GetPositionIK, "/compute_ik", callback_group=self.cb)
        self.fk = self.create_client(GetPositionFK, "/compute_fk", callback_group=self.cb)
        self.clear_octomap = self.create_client(Empty, "/clear_octomap", callback_group=self.cb)
        self.get_scene = self.create_client(GetPlanningScene, "/get_planning_scene", callback_group=self.cb)
        self.apply_scene = self.create_client(ApplyPlanningScene, "/apply_planning_scene", callback_group=self.cb)
        self.nav = ActionClient(self, NavigateToPose, "/navigate_to_pose", callback_group=self.cb)
        self.spin = ActionClient(self, Spin, "/spin", callback_group=self.cb)
        self.drive_on_heading = ActionClient(self, DriveOnHeading, "/drive_on_heading", callback_group=self.cb)
        self.arm_ctl = {a: ActionClient(self, FollowJointTrajectory, f"/{a}_arm_controller/follow_joint_trajectory",
                                        callback_group=self.cb) for a in ("left", "right")}
        self.head_ctl = ActionClient(self, FollowJointTrajectory, "/head_controller/follow_joint_trajectory",
                                     callback_group=self.cb)
        self.grip_ctl = {a: ActionClient(self, FollowJointTrajectory, f"/{a}_gripper_controller/follow_joint_trajectory",
                                         callback_group=self.cb) for a in ("left", "right")}
        self.perception = self.create_client(DetectObjects, "/perception/detect", callback_group=self.cb)
        self.locate = self.create_client(LocateInWrist, "/perception/locate_in_wrist", callback_group=self.cb)
        self.gripper_ctl = {a: ActionClient(self, FollowJointTrajectory, f"/{a}_gripper_controller/follow_joint_trajectory",
                                            callback_group=self.cb) for a in ("left", "right")}
        self.estop_clients = {b: self.create_client(SetBool, f"/emergency_stop_{b}", callback_group=self.cb)
                              for b in ("xlerobot_bus1", "xlerobot_bus2")}
        self.cmd_pub = self.create_publisher(TwistStamped, "/diff_drive_controller/cmd_vel", 10)

        for name, action, fn in (("navigate_to", NavigateTo, self.navigate_to), ("look_at", LookAt, self.look_at),
                                 ("detect", Detect, self.detect), ("move_arm", MoveArm, self.move_arm),
                                 ("approach", Approach, self.approach), ("touch", Touch, self.touch),
                                 ("align", Align, self.align), ("grasp", Grasp, self.grasp), ("place", Place, self.place)):
            ActionServer(self, action, f"/skills/{name}", execute_callback=self._wrap(name, action, fn),
                         goal_callback=lambda g: GoalResponse.ACCEPT,
                         cancel_callback=lambda g: CancelResponse.ACCEPT, callback_group=self.cb)
        self.get_logger().info("skills ready: /skills/{navigate_to, look_at, detect, move_arm, approach, touch, align, grasp, place}")

    # ---- state ----
    def _on_joints(self, m):
        self.joints.update(zip(m.name, m.position))
        self._joint_time = time.monotonic()

    def _follow(self, on):
        """Start (or stop, when the last skill ends) following /joint_states and TF; waits for fresh data on start."""
        with self._follow_lock:
            if on:
                self._followers += 1
                if self._followers == 1:
                    self._joint_sub = self.create_subscription(JointState, "/joint_states", self._on_joints, 10,
                                                               callback_group=self._state_group)
                    self._tf_listener = TransformListener(self.tf, self)
            else:
                self._followers -= 1
                if self._followers == 0:
                    self.destroy_subscription(self._joint_sub)
                    self._tf_listener.unregister()
                    self._joint_sub = self._tf_listener = None
        if on:
            t0 = time.monotonic()
            while time.monotonic() - self._joint_time > 0.2 and time.monotonic() - t0 < 2.0:
                time.sleep(0.02)
            time.sleep(0.15)                                     # a few TF messages after the static ones

    def _on_urdf(self, m):
        self.urdf = m.data
        try:
            self.head = geo.joint_info(m.data, HEAD_JOINTS)
        except ValueError as e:
            self.get_logger().warning(f"no head in the robot description: {e}")

    def _on_camera_info(self, m):
        self.camera_frame = self.camera_frame or m.header.frame_id
        if self._camera_sub is not None:
            self.destroy_subscription(self._camera_sub)
            self._camera_sub = None

    def _safe(self):
        if self.estop_active:
            return "the safety supervisor's e-stop is active"
        if not self.presence_ok:
            return "no operator presence heartbeat (/mcp_presence_ok)"
        return None

    # ---- plumbing ----
    def _wrap(self, name, action, fn):
        def execute(goal_handle):
            result = action.Result()
            self._follow(True)
            try:
                fn(goal_handle, result)
                result.result.code, result.result.message = R.SUCCEEDED, result.result.message or "done"
            except SkillError as e:
                result.result.code, result.result.message = e.code, e.message
            except Exception as e:                              # noqa: BLE001
                self.get_logger().error(f"{name}: {e!r}")
                result.result.code, result.result.message = R.FAILED, f"{type(e).__name__}: {e}"
            finally:
                self._follow(False)
            if result.result.code == R.SUCCEEDED:
                goal_handle.succeed()
            elif result.result.code == R.PREEMPTED and goal_handle.is_cancel_requested:
                goal_handle.canceled()
            else:
                goal_handle.abort()
            self.get_logger().info(f"{name}: {result.result.code} {result.result.message}")
            return result
        return execute

    def _claim(self, skill, resources):
        with self.res_lock:
            busy = [r for r in resources if r in self.resources]
            if busy:
                raise SkillError(R.FAILED, f"{', '.join(busy)} in use by {self.resources[busy[0]]}")
            for r in resources:
                self.resources[r] = skill

    def _release(self, resources):
        with self.res_lock:
            for r in resources:
                self.resources.pop(r, None)

    def _wait(self, future, timeout, goal_handle=None, guard=True, on_stop=None):
        """Wait for a future while watching cancel, safety and the timeout. on_stop() runs before raising."""
        done = threading.Event()
        future.add_done_callback(lambda f: done.set())
        deadline = time.monotonic() + timeout
        while not done.wait(0.05):
            if goal_handle is not None and goal_handle.is_cancel_requested:
                on_stop and on_stop(False)
                raise SkillError(R.PREEMPTED, "cancelled")
            unsafe = guard and self._safe()
            if unsafe:
                on_stop and on_stop(True)
                raise SkillError(R.SAFETY_STOP, unsafe)
            if time.monotonic() > deadline:
                on_stop and on_stop(False)
                raise SkillError(R.TIMEOUT, f"no result within {timeout:.0f} s")
        return future.result()

    def _estop(self, buses):
        for b in buses:
            c = self.estop_clients.get(b)
            if c is not None and c.service_is_ready():
                c.call_async(SetBool.Request(data=True))

    def _hold(self, group):
        """Stop an arm where it is, whatever is driving it: a one-point trajectory at the current joint positions
        replaces the controller's running trajectory at once (a cancelled MoveIt execution can keep running)."""
        arm = group.split("_")[0]
        client = self.arm_ctl.get(arm)
        joints = motion.GROUP_JOINTS.get(f"{arm}_arm", [])
        if client is None or not all(j in self.joints for j in joints) or not client.server_is_ready():
            return
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(joints)
        goal.trajectory.points = [JointTrajectoryPoint(positions=[float(self.joints[j]) for j in joints],
                                                       time_from_start=DurationMsg(sec=0, nanosec=100_000_000))]
        client.send_goal_async(goal)
        self.get_logger().warning(f"{group}: holding where it is")

    def _stop_base(self):
        for _ in range(5):
            cmd = TwistStamped()
            cmd.header.stamp = self.get_clock().now().to_msg()
            self.cmd_pub.publish(cmd)
            time.sleep(0.05)

    def _lookup(self, target, source, timeout=1.0):
        try:
            return geo.transform_to_matrix(self.tf.lookup_transform(target, source, Time(), timeout=Duration(seconds=timeout)))
        except Exception as e:
            raise SkillError(R.FAILED, f"no transform {target} <- {source}: {e}") from e

    def _point_in(self, frame, ps):
        """PointStamped or PoseStamped -> numpy point in `frame` (latest transform)."""
        p = ps.point if isinstance(ps, PointStamped) else ps.pose.position
        return (self._lookup(frame, ps.header.frame_id) @ [p.x, p.y, p.z, 1.0])[:3]

    def _require_safe(self):
        unsafe = self._safe()
        if unsafe:
            raise SkillError(R.SAFETY_STOP, unsafe)

    def _send(self, client, goal, what, feedback=None, timeout=10.0):
        if not client.wait_for_server(timeout_sec=5.0):
            raise SkillError(R.FAILED, f"{what} is not available")
        handle = self._wait(client.send_goal_async(goal, feedback_callback=feedback), timeout, guard=False)
        if handle is None or not handle.accepted:
            raise SkillError(R.FAILED, f"{what} refused the goal")
        return handle

    # ---- MoveIt ----
    def _move_group(self, skill, goal_handle, request, group, timeout=None, feedback=None):
        """Plan, then execute: a planning failure is NOT_REACHABLE, a failure while moving is reported as such."""
        if request.max_velocity_scaling_factor <= 0.0:      # MoveIt's time parameterisation takes 0 as full speed
            request.max_velocity_scaling_factor = request.max_acceleration_scaling_factor = self.default_scaling
        bus = motion.GROUP_BUS[group]
        self._require_safe()
        self._claim(skill, [bus])
        try:
            for attempt in range(2):
                handle = self._send(self.move_group, MoveGroup.Goal(request=request, planning_options=PlanningOptions(plan_only=True)),
                                    "move_group (/move_action)")
                res = self._wait(handle.get_result_async(), 30.0, goal_handle,
                                 on_stop=lambda unsafe, handle=handle: handle.cancel_goal_async())
                if res.result.error_code.val == 1 or attempt == 1:
                    break
                contacts = self._start_state_contacts(group)
                # stale octomap voxels where the arm itself stands (it sat there while the map filled in): clear once
                if not contacts or any("<octomap>" not in c for c in contacts.split(", ")):
                    break
                if self.clear_octomap.wait_for_service(timeout_sec=2.0):
                    self.get_logger().info(f"{skill}: start state inside stale octomap voxels, clearing the octomap")
                    self._wait(self.clear_octomap.call_async(Empty.Request()), 5.0, guard=False)
                    time.sleep(0.3)
            if res.result.error_code.val != 1:
                contacts = self._start_state_contacts(group)
                if contacts:
                    raise SkillError(R.COLLISION, f"the start state is in collision: {contacts}")
                code = motion.moveit_code(res.result.error_code.val)
                raise SkillError(R.NOT_REACHABLE if code == R.FAILED else code,
                                 f"no motion plan (MoveIt error code {res.result.error_code.val})")
            if feedback is not None:
                feedback("moving")
            self._require_safe()
            handle = self._send(self.execute, ExecuteTrajectory.Goal(trajectory=res.result.planned_trajectory),
                                "move_group (/execute_trajectory)")

            def stop(unsafe):
                handle.cancel_goal_async()
                self._hold(group)
            res = self._wait(handle.get_result_async(), timeout or self.arm_timeout, goal_handle, on_stop=stop)
            if res.result.error_code.val != 1:
                raise SkillError(motion.moveit_code(res.result.error_code.val),
                                 f"failed while moving (MoveIt error code {res.result.error_code.val})")
        finally:
            self._release([bus])

    OCTOMAP = "<octomap>"

    def _scene(self, scene):
        if not (self.get_scene.wait_for_service(timeout_sec=2.0) and self.apply_scene.wait_for_service(timeout_sec=2.0)):
            raise SkillError(R.FAILED, "move_group's planning scene services are not available")
        res = self._wait(self.apply_scene.call_async(ApplyPlanningScene.Request(scene=scene)), 5.0, guard=False)
        if not res.success:
            raise SkillError(R.FAILED, "move_group refused the planning scene change")

    def _near_table(self, arm, table_z, allow):
        """For a move to an object on the table (approach, touch): the jaws may touch the octomap, which at 5 cm voxels
        plus padding covers the target and the table under it; everything else, the wrist camera included, keeps
        avoiding it. The table also becomes a box at the height perception measured plus a margin for the arm's sag.
        Undone with allow=False."""
        req = GetPlanningScene.Request(components=PlanningSceneComponents(components=PlanningSceneComponents.ALLOWED_COLLISION_MATRIX))
        acm = self._wait(self.get_scene.call_async(req), 5.0, guard=False).scene.allowed_collision_matrix
        names = list(acm.entry_names)
        if self.OCTOMAP not in names:
            for e in acm.entry_values:
                e.enabled.append(False)
            names.append(self.OCTOMAP)
            acm.entry_names = names
            acm.entry_values.append(AllowedCollisionEntry(enabled=[False] * len(names)))
        o = names.index(self.OCTOMAP)
        for i, link in enumerate(names):
            if link in (f"{arm}_arm_gripper_link", f"{arm}_arm_moving_jaw_link"):
                acm.entry_values[i].enabled[o] = allow
                acm.entry_values[o].enabled[i] = allow
        scene = PlanningScene(is_diff=True)
        scene.allowed_collision_matrix = acm
        table = CollisionObject(id="skill_table")
        table.header.frame_id = BASE_FRAME
        min_x = self.table_min_x
        if allow:                                             # stay clear of claws that hang down near the robot
            for a in ("left", "right"):
                try:
                    p = self._tip_in_base(a)
                except SkillError:
                    continue
                if p[2] < table_z + self.table_margin + 0.03 and a != arm:
                    min_x = max(min_x, p[0] + 0.03)
            try:
                own = self._tip_in_base(arm)
                if own[2] < table_z + self.table_margin + 0.03:
                    min_x = max(min_x, own[0] + 0.03)
            except SkillError:
                pass
        if allow and self.table_box:
            table.operation = CollisionObject.ADD
            table.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[0.8, 1.2, 0.04])]
            table.primitive_poses = [Pose(position=Point(x=min_x + 0.4, y=0.0, z=float(table_z) + self.table_margin - 0.02))]
        else:
            table.operation = CollisionObject.REMOVE
        scene.world.collision_objects = [table]
        self._scene(scene)

    def _tip_in_base(self, arm):
        T = self._lookup(BASE_FRAME, motion.GROUP_TIP_LINK[f"{arm}_arm"])
        return (T @ [*self.tip[arm], 1.0])[:3]

    def _state(self, overrides=None):
        st = RobotState()
        js = dict(self.joints)
        js.update(overrides or {})
        st.joint_state.name = list(js)
        st.joint_state.position = [float(v) for v in js.values()]
        return st

    def _ik(self, arm, link_pos, R, seed, collisions=True):
        """Joints putting the gripper link at `link_pos` (position-only IK, seeded), or None."""
        group = f"{arm}_arm"
        req = GetPositionIK.Request()
        req.ik_request.group_name = group
        req.ik_request.ik_link_name = motion.GROUP_TIP_LINK[group]
        req.ik_request.robot_state = self._state(seed)
        req.ik_request.avoid_collisions = collisions
        req.ik_request.timeout = DurationMsg(sec=1, nanosec=0)
        ps = req.ik_request.pose_stamped
        ps.header.frame_id = BASE_FRAME
        ps.pose.position = Point(x=float(link_pos[0]), y=float(link_pos[1]), z=float(link_pos[2]))
        q = geo.matrix_to_quat(R)
        ps.pose.orientation.x, ps.pose.orientation.y, ps.pose.orientation.z, ps.pose.orientation.w = q
        res = self._wait(self.ik.call_async(req), 5.0, guard=False)
        if res.error_code.val != 1:
            return None
        sol = dict(zip(res.solution.joint_state.name, res.solution.joint_state.position))
        return {j: sol[j] for j in motion.GROUP_JOINTS[group] if j in sol}

    def _fk(self, arm, joints):
        """4x4 of the gripper link (base frame) for these arm joints."""
        req = GetPositionFK.Request(fk_link_names=[motion.GROUP_TIP_LINK[f"{arm}_arm"]], robot_state=self._state(joints))
        req.header.frame_id = BASE_FRAME
        res = self._wait(self.fk.call_async(req), 5.0, guard=False)
        if res.error_code.val != 1 or not res.pose_stamped:
            raise SkillError(R.FAILED, f"forward kinematics failed ({res.error_code.val})")
        return geo.pose_to_matrix(res.pose_stamped[0].pose)

    def _solve_tip(self, arm, target, seed_overrides=None, collisions=True, iterations=8, tol=0.002):
        """Joints putting the tool point at `target`. Position-only IK can only place the gripper link, and where the
        link must be depends on the hand's orientation, which IK chooses: so alternate IK for the link and forward
        kinematics for the orientation until the tool point lands within `tol`. Returns (joints, error m) or (None, None)."""
        if not (self.ik.wait_for_service(timeout_sec=2.0) and self.fk.wait_for_service(timeout_sec=2.0)):
            raise SkillError(R.FAILED, "move_group's IK and FK services are not available")
        tip = np.asarray(self.tip[arm])
        seed = {j: self.joints[j] for j in motion.GROUP_JOINTS[f"{arm}_arm"] if j in self.joints}
        seed.update(seed_overrides or {})
        T = self._fk(arm, seed)
        best, best_err = None, None
        rng = np.random.default_rng(0)
        for _ in range(iterations):
            joints = None
            for attempt in range(4):                          # collision-checked IK can give up near a dense octomap
                s0 = seed if attempt == 0 else {j: v + (rng.normal(0, 0.15) if j not in (seed_overrides or {}) else 0.0)
                                                for j, v in seed.items()}
                joints = self._ik(arm, np.asarray(target) - T[:3, :3] @ tip, T[:3, :3], s0, collisions)
                if joints is not None:
                    break
            if joints is None:
                break
            joints.update(seed_overrides or {})                  # held joints (the wrist roll) stay where asked
            T = self._fk(arm, joints)
            err = float(np.linalg.norm(T[:3, :3] @ tip + T[:3, 3] - np.asarray(target)))
            if best_err is None or err < best_err:
                best, best_err = joints, err
            if err <= tol:
                break
            seed = joints
        return best, best_err

    def _solve_tip_multi(self, arm, target, overrides=None):
        """_solve_tip_ls from the current joints, then from a few generic reaching postures (shoulder pan pointed at
        the target); the best result. Folded near its limits, an arm can sit in a local minimum of the tool-point error."""
        best = self._solve_tip_ls(arm, target, overrides)
        if best[1] < 0.002:
            return best
        try:
            sh = self._lookup(BASE_FRAME, f"{arm}_arm_shoulder_link")[:3, 3]
        except SkillError:
            sh = np.zeros(3)
        az = math.atan2(target[1] - sh[1], target[0] - sh[0])
        pan0 = self.joints.get(f"{arm}_arm_shoulder_pan_joint", 0.0)
        for lift in (1.0, 1.5, 2.0):
            for elbow in (-1.2, -1.8):
                for pan in (pan0, pan0 + az, pan0 - az):
                    seed = dict(overrides or {})
                    seed.update({f"{arm}_arm_shoulder_pan_joint": pan, f"{arm}_arm_shoulder_lift_joint": lift,
                                 f"{arm}_arm_elbow_flex_joint": elbow, f"{arm}_arm_wrist_flex_joint": -0.6})
                    cand = self._solve_tip_ls(arm, target, seed)
                    if cand[1] < best[1]:
                        best = cand
                    if best[1] < 0.002:
                        return best
        return best

    def _solve_tip_ls(self, arm, target, overrides=None, iterations=30):
        """Joints putting the tool point at `target`, by damped least squares on shoulder pan, lift, elbow and wrist flex
        (the wrist roll held), staying near the current joints and inside the joint limits. Converges from any start,
        where alternating position-only IK and FK can oscillate. Returns (joints, error m)."""
        names = [f"{arm}_arm_{j}_joint" for j in ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex")]
        try:
            lim = geo.joint_info(self.urdf, names) if self.urdf else {}
        except ValueError:
            lim = {}
        tip = np.asarray(self.tip[arm])
        q = {j: self.joints[j] for j in motion.GROUP_JOINTS[f"{arm}_arm"] if j in self.joints}
        q.update(overrides or {})
        q0 = dict(q)

        def tip_of(qd):
            T = self._fk(arm, qd)
            return T[:3, :3] @ tip + T[:3, 3]

        err = None
        for _ in range(iterations):
            r = tip_of(q) - np.asarray(target)
            err = float(np.linalg.norm(r))
            if err < 0.001:
                break
            J = np.zeros((3, len(names)))
            for k, n in enumerate(names):
                qd = dict(q)
                qd[n] += 1e-3
                J[:, k] = (tip_of(qd) - np.asarray(target) - r) / 1e-3
            lam = 0.05 if err > 0.02 else 0.01
            reg = np.array([q[n] - q0[n] for n in names]) * 0.002   # a little pull towards the start posture
            dq = -np.linalg.solve(J.T @ J + lam ** 2 * np.eye(len(names)), J.T @ r + reg)
            dq = np.clip(dq, -0.3, 0.3)
            for k, n in enumerate(names):
                lo, hi = (lim[n]["lower"], lim[n]["upper"]) if n in lim else (-math.pi, math.pi)
                q[n] = float(np.clip(q[n] + dq[k], lo, hi))
        return q, float(np.linalg.norm(tip_of(q) - np.asarray(target)))

    def _solve_fixed_hand(self, arm, q0, target, R0, iterations=4):
        """Joints near `q0` putting the tool point at `target` with the hand's orientation kept at R0 (base frame), by
        damped least squares on shoulder pan, lift, elbow and wrist flex with numerical derivatives from FK. Keeping the
        orientation keeps the model's tool-point error constant, so the real tip moves the way the model's does."""
        names = [f"{arm}_arm_{j}_joint" for j in ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex")]
        tip = np.asarray(self.tip[arm])
        q = dict(q0)

        def residual(qd):
            T = self._fk(arm, qd)
            pos = T[:3, :3] @ tip + T[:3, 3] - np.asarray(target)
            Rerr = R0.T @ T[:3, :3]                              # rotation vector of the orientation change
            ang = np.array([Rerr[2, 1] - Rerr[1, 2], Rerr[0, 2] - Rerr[2, 0], Rerr[1, 0] - Rerr[0, 1]]) / 2.0
            return np.concatenate([pos, 0.05 * ang])             # 1 rad of tilt weighs like 5 cm of position

        for _ in range(iterations):
            r = residual(q)
            if np.linalg.norm(r[:3]) < 0.0005:
                break
            J = np.zeros((6, len(names)))
            for k, n in enumerate(names):
                qd = dict(q)
                qd[n] += 1e-3
                J[:, k] = (residual(qd) - r) / 1e-3
            dq = -np.linalg.solve(J.T @ J + 1e-6 * np.eye(len(names)), J.T @ r)
            for k, n in enumerate(names):
                q[n] += float(dq[k])
        return q, float(np.linalg.norm(residual(q)[:3]))

    def _move_tip(self, skill, goal_handle, arm, target, scaling, feedback=None, joints=None):
        """Put the arm's tool point at `target` (base frame): solve the joints (see _solve_tip), plan to them, then read
        the tool point back through TF (the arm stops short under gravity, which the encoders see) and re-solve from
        there for the remaining error."""
        group = f"{arm}_arm"
        overrides = {j: v for j, (v, _) in (joints or {}).items()}
        sol, err = self._solve_tip(arm, target, overrides)
        if sol is None or err > 0.01:
            # collision-checked IK can run out of time (a large octomap, MoveIt still loading its scene): solve without
            # and check the result, which also names what is in the way
            free, ferr = self._solve_tip(arm, target, overrides, collisions=False)
            if free is None or ferr > 0.01:
                free, ferr = self._solve_tip_multi(arm, target, overrides)
            if ferr > 0.01:
                raise SkillError(R.NOT_REACHABLE, f"out of reach for the tool point ({ferr * 1000:.0f} mm short)")
            contacts = self._contacts(group, free)
            if contacts:
                raise SkillError(R.NOT_REACHABLE, f"reachable, but the pose is in collision: {contacts}")
            sol = free
        self._move_group(skill, goal_handle, motion.joint_goal_request(group, sol, scaling), group, feedback=feedback)
        goal = np.asarray(target, float)
        best_q, best_e = None, None
        for step in range(self.correct_steps + 1):
            time.sleep(0.4)                                      # let the servos settle and TF catch up
            e = np.asarray(target) - self._tip_in_base(arm)
            ne = float(np.linalg.norm(e))
            self.get_logger().info(f"{skill}: tool point {np.round(e * 1000).astype(int).tolist()} mm from the goal after move {step + 1}")
            if best_e is not None and ne > best_e:              # the correction made it worse: back to the best pose
                self._move_group(skill, goal_handle, motion.joint_goal_request(group, best_q, scaling), group)
                ne = best_e
                break
            best_q, best_e = {j: self.joints[j] for j in motion.GROUP_JOINTS[group]}, ne
            if ne <= self.correct_tol or step == self.correct_steps:
                break
            goal = goal + e
            # stay with this posture: least squares from the current joints, not a fresh IK that may pick another one
            sol, serr = self._solve_tip_ls(arm, goal, overrides)
            if serr > 0.005:                                     # far from here (the first move from rest): IK, but only
                ik, ierr = self._solve_tip(arm, goal, overrides)  # if it keeps the posture (no swing through the scene)
                here = {j: self.joints[j] for j in motion.GROUP_JOINTS[group]}
                jump = max(abs(ik[j] - here[j]) for j in here if j in ik) if ik is not None else float("nan")
                self.get_logger().info(f"{skill}: correction by IK, error {ierr if ierr is not None else float('nan'):.4f} m, "
                                       f"largest joint change {jump:.2f} rad")
                if ik is not None and ierr < serr and jump < self.correct_max_jump:
                    sol, serr = ik, ierr
            if serr > 0.01:                                      # a partial correction still helps: the next step refines it
                break
            if feedback is not None:
                feedback("correcting")
            self._move_group(skill, goal_handle, motion.joint_goal_request(group, sol, scaling), group)
        if ne > self.max_tip_error:
            raise SkillError(R.NOT_REACHABLE, f"the tool point ended {ne * 1000:.0f} mm from the goal")
        return ne

    def _contacts(self, group, joints):
        if not self.validity.wait_for_service(timeout_sec=1.0):
            return ""
        req = GetStateValidity.Request(group_name=group, robot_state=self._state(joints))
        res = self._wait(self.validity.call_async(req), 5.0, guard=False)
        return "" if res.valid else ", ".join(sorted({f"{c.contact_body_1} - {c.contact_body_2}" for c in res.contacts}))

    def _start_state_contacts(self, group):
        """'a - b, c - d' when MoveIt finds the current state in collision, else ''. MoveIt reports a refused start state
        only as a generic failure, so this tells the planner why."""
        if not self.validity.wait_for_service(timeout_sec=1.0):
            return ""
        req = GetStateValidity.Request(group_name=group, robot_state=RobotState())
        req.robot_state.joint_state.name = list(self.joints)
        req.robot_state.joint_state.position = [float(v) for v in self.joints.values()]
        try:
            res = self._wait(self.validity.call_async(req), 5.0, guard=False)
        except SkillError:
            return ""
        if res.valid:
            return ""
        return ", ".join(sorted({f"{c.contact_body_1} - {c.contact_body_2}" for c in res.contacts}))

    # ---- skills ----
    def navigate_to(self, goal_handle, result):
        g = goal_handle.request
        pose = PoseStamped()
        if g.waypoint:
            w = motion.load_waypoints(self.waypoints_file).get(g.waypoint)
            if w is None:
                raise SkillError(R.NOT_FOUND, f"no waypoint '{g.waypoint}'")
            pose.header.frame_id = "map"
            pose.pose.position.x, pose.pose.position.y = float(w["x"]), float(w["y"])
            q = geo.yaw_quat(float(w["yaw"]))
            pose.pose.orientation.x, pose.pose.orientation.y, pose.pose.orientation.z, pose.pose.orientation.w = q
        else:
            pose = g.pose
            if not pose.header.frame_id:
                raise SkillError(R.FAILED, "neither a waypoint nor a pose with a frame")
        pose.header.stamp = self.get_clock().now().to_msg()
        straight = float(g.final_straight_m)
        o = pose.pose.orientation
        goal_yaw = geo.yaw_of_matrix(geo.quat_to_matrix(o.x, o.y, o.z, o.w))
        nav_pose = pose
        if straight > 0.0:                                   # the staging pose, `straight` back along the heading
            nav_pose = PoseStamped()
            nav_pose.header = pose.header
            nav_pose.pose.orientation = pose.pose.orientation
            nav_pose.pose.position = Point(x=pose.pose.position.x - straight * math.cos(goal_yaw),
                                           y=pose.pose.position.y - straight * math.sin(goal_yaw), z=0.0)
        self._require_safe()
        self._claim("navigate_to", ["base"])
        fb = NavigateTo.Feedback()
        try:
            fb.phase = "waiting_for_nav2"
            goal_handle.publish_feedback(fb)

            def on_fb(m):
                fb.phase = "recovering" if m.feedback.number_of_recoveries else "driving"
                fb.distance_remaining_m = float(m.feedback.distance_remaining) + straight
                goal_handle.publish_feedback(fb)
            handle = self._send(self.nav, NavigateToPose.Goal(pose=nav_pose), "Nav2 (/navigate_to_pose)", feedback=on_fb)

            def stop(unsafe):
                handle.cancel_goal_async()
                self._stop_base()
            res = self._wait(handle.get_result_async(), g.timeout_s or self.nav_timeout, goal_handle, on_stop=stop)
            if res.status != GoalStatus.STATUS_SUCCEEDED:
                err = getattr(res.result, "error_msg", "") or getattr(res.result, "error_code", "")
                raise SkillError(R.PREEMPTED if res.status == GoalStatus.STATUS_CANCELED else R.NOT_REACHABLE,
                                 f"Nav2 ended with status {res.status} {err}".strip())
            if straight > 0.0:
                self._straight_in(goal_handle, pose, goal_yaw, fb)
            result.result.message = f"arrived at {g.waypoint or 'the pose'}" + (" (straight in)" if straight > 0 else "")
        finally:
            self._release(["base"])

    def _straight_in(self, goal_handle, pose, goal_yaw, fb):
        """From the staging pose: turn to the goal's exact heading, then drive straight to the goal (Nav2's spin and
        drive_on_heading behaviors, both collision checked on the local costmap)."""
        frame = pose.header.frame_id
        T = self._lookup(frame, BASE_FRAME)
        yaw_err = math.atan2(math.sin(goal_yaw - geo.yaw_of_matrix(T[:3, :3])), math.cos(goal_yaw - geo.yaw_of_matrix(T[:3, :3])))
        if abs(yaw_err) > 0.01:
            fb.phase = "aligning"
            goal_handle.publish_feedback(fb)
            self._behavior(goal_handle, self.spin, Spin.Goal(target_yaw=float(yaw_err), time_allowance=DurationMsg(sec=15)),
                           "Nav2 spin (/spin)", 20.0)
            time.sleep(0.3)
            T = self._lookup(frame, BASE_FRAME)
        # what is left along the heading; across it, the staging pose's error stays (Nav2's goal tolerance)
        d = np.array([pose.pose.position.x, pose.pose.position.y]) - T[:2, 3]
        along = float(d @ [math.cos(goal_yaw), math.sin(goal_yaw)])
        across = float(d @ [-math.sin(goal_yaw), math.cos(goal_yaw)])
        self.get_logger().info(f"navigate_to: straight in {along:.3f} m, {across * 100:+.1f} cm to the side of the line")
        if along > 0.01:
            fb.phase = "straight_in"
            goal_handle.publish_feedback(fb)
            self._behavior(goal_handle, self.drive_on_heading,
                           DriveOnHeading.Goal(target=Point(x=along), speed=0.1,
                                               time_allowance=DurationMsg(sec=int(along / 0.1) + 10)),
                           "Nav2 drive_on_heading (/drive_on_heading)", along / 0.1 + 15.0)

    def _behavior(self, goal_handle, client, goal, what, timeout):
        handle = self._send(client, goal, what)

        def stop(unsafe):
            handle.cancel_goal_async()
            self._stop_base()
        res = self._wait(handle.get_result_async(), timeout, goal_handle, on_stop=stop)
        if res.status != GoalStatus.STATUS_SUCCEEDED:
            code = getattr(res.result, "error_code", "")
            raise SkillError(R.PREEMPTED if res.status == GoalStatus.STATUS_CANCELED else
                             (R.COLLISION if code in (703, 723) else R.NOT_REACHABLE),
                             f"{what} ended with status {res.status} {code}".strip())

    def _joints_to(self, goal_handle, client, joints, q, duration, bus, what):
        """Send one point straight to a joint trajectory controller (no planning) and wait for it."""
        self._joints_path(goal_handle, client, joints, [q], duration, what)

    def _joints_path(self, goal_handle, client, joints, path, dt, what):
        """Send points `dt` apart straight to a joint trajectory controller (no planning) and wait for the end."""
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(joints)
        t = 0.0
        for q in path:
            t += dt
            goal.trajectory.points.append(JointTrajectoryPoint(
                positions=[float(v) for v in q], time_from_start=DurationMsg(sec=int(t), nanosec=int((t % 1) * 1e9))))
        handle = self._send(client, goal, what)

        def stop(unsafe):
            handle.cancel_goal_async()
        res = self._wait(handle.get_result_async(), t + 5.0, goal_handle, on_stop=stop)
        if res.result.error_code != FollowJointTrajectory.Result.SUCCESSFUL:
            raise SkillError(R.FAILED, f"{what} error {res.result.error_code} {res.result.error_string}")

    def _on_loads(self, m):
        for n, iv in zip(m.joint_names, m.interface_values):
            if "effort" in iv.interface_names:
                self.loads[n] = iv.values[list(iv.interface_names).index("effort")]

    def _load(self, arm, seconds=0.2):
        """Mean effort of the joints that carry the arm (shoulder lift, elbow, wrist flex) over a short window."""
        names = [f"{arm}_arm_{j}_joint" for j in ("shoulder_lift", "elbow_flex", "wrist_flex")]
        acc, t0 = [], time.monotonic()
        while time.monotonic() - t0 < seconds:
            if all(n in self.loads for n in names):
                acc.append([self.loads[n] for n in names])
            time.sleep(0.01)
        return np.mean(acc, axis=0) if acc else np.zeros(3)

    def _head_to(self, goal_handle, q, timeout=10.0):
        missing = [j for j in HEAD_JOINTS if j not in self.joints]
        if missing:
            raise SkillError(R.FAILED, f"no joint state for {', '.join(missing)}")
        now = np.array([self.joints[j] for j in HEAD_JOINTS])
        t = max(0.4, float(np.max(np.abs(np.asarray(q) - now))) / HEAD_SPEED)
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = HEAD_JOINTS
        goal.trajectory.points = [JointTrajectoryPoint(positions=[float(v) for v in q],
                                                       time_from_start=DurationMsg(sec=int(t), nanosec=int((t % 1) * 1e9)))]
        handle = self._send(self.head_ctl, goal, "the head controller")

        def stop(unsafe):
            handle.cancel_goal_async()
        res = self._wait(handle.get_result_async(), t + timeout, goal_handle, on_stop=stop)
        if res.result.error_code != FollowJointTrajectory.Result.SUCCESSFUL:
            raise SkillError(R.FAILED, f"head controller error {res.result.error_code} {res.result.error_string}")
        time.sleep(0.3)                                          # let /joint_states and TF catch up

    def look_at(self, goal_handle, result):
        g = goal_handle.request
        self._require_safe()
        bus = motion.GROUP_BUS["head"]
        self._claim("look_at", [bus])
        fb = LookAt.Feedback()
        try:
            if g.named_position:
                entry = motion.load_positions(self.positions_file).get(g.named_position)
                if entry is None or entry.get("group") != "head":
                    raise SkillError(R.NOT_FOUND, f"no head position '{g.named_position}'")
                fb.phase = "moving"
                goal_handle.publish_feedback(fb)
                self._head_to(goal_handle, [entry["joints"][j] for j in HEAD_JOINTS])
                result.result.message = f"head at '{g.named_position}'"
                return
            frame = self.camera_frame or self.camera_frame_fallback      # no camera_info (camera down, or mock hardware)
            if self.head is None or not frame:
                raise SkillError(R.FAILED, "no robot description or head camera frame yet")
            tol = math.radians(g.tolerance_deg) if g.tolerance_deg > 0 else self.look_tol
            target = self._point_in(BASE_FRAME, g.target)
            lim = np.array([[self.head[j]["lower"], self.head[j]["upper"]] for j in HEAD_JOINTS])
            err = math.pi
            for _ in range(5):
                Tc = self._lookup(BASE_FRAME, frame)
                axes = [self._lookup(BASE_FRAME, self.head[j]["child"])[:3, :3] @ self.head[j]["axis"] for j in HEAD_JOINTS]
                dq, err = geo.aim_step(Tc[:3, 3], Tc[:3, 2], target, axes)
                fb.phase, fb.error_deg = "aiming", math.degrees(err)
                goal_handle.publish_feedback(fb)
                if err < tol:
                    break
                q = np.array([self.joints[j] for j in HEAD_JOINTS]) + dq
                clipped = np.clip(q, lim[:, 0], lim[:, 1])
                if np.allclose(clipped, [self.joints[j] for j in HEAD_JOINTS], atol=1e-3):
                    break                                        # at a limit, nothing left to do
                self._head_to(goal_handle, clipped)
            result.error_deg = math.degrees(err)
            if err >= tol:
                raise SkillError(R.NOT_REACHABLE, f"the head points {math.degrees(err):.1f} deg off the target (at its limits)")
            result.result.message = f"looking at the target, {math.degrees(err):.1f} deg off"
        finally:
            self._release([bus])

    def touch(self, goal_handle, result):
        g = goal_handle.request
        arm = g.arm
        if arm not in ("left", "right"):
            raise SkillError(R.FAILED, "arm must be left or right")
        group = f"{arm}_arm"
        size = g.object.size_m or 0.028
        centre = self._point_in(BASE_FRAME, g.object.pose)
        top, bottom = centre[2] + size / 2.0, centre[2] - size / 2.0
        result.expected_z, result.contact_z = float(top), float("nan")
        step = g.step_m or self.touch_step
        floor = max(top - (g.max_travel_m or self.touch_travel), bottom + 0.005)
        tip0 = self._tip_in_base(arm)
        if tip0[2] < top + 0.005:
            raise SkillError(R.FAILED, f"the tool point is not above the object ({(tip0[2] - top) * 1000:.0f} mm): approach first")
        if np.linalg.norm(tip0[:2] - centre[:2]) > 0.03:
            raise SkillError(R.FAILED, f"the tool point is {np.linalg.norm(tip0[:2] - centre[:2]) * 100:.1f} cm beside the object: approach first")
        self._require_safe()
        bus = motion.GROUP_BUS[group]
        self._claim("touch", [bus])
        load_sub = self.create_subscription(DynamicJointState, "/dynamic_joint_states", self._on_loads, 10,
                                            callback_group=self._state_group)
        joints = motion.GROUP_JOINTS[group]
        start = [self.joints[j] for j in joints]
        fb = Touch.Feedback(phase="descending")
        retreat = not g.stay
        try:
            prev_load = self._load(arm, 0.4)
            # Steps are taken on the measured tool point: each command aims one step below where the tip really is,
            # corrected by how far the last command missed (the arm sags under gravity), and the travel limit is
            # checked against the measured height, never the commanded one. The same feedback steers the tip over
            # the object's centre on the way down: approach leaves it up to 15 mm off, enough to land on an edge.
            z_prev = tip0[2]
            sag = 0.0
            xy_bias = np.zeros(2)
            tip_now = tip0
            q_cmd = {j: self.joints[j] for j in joints}
            R0 = self._fk(arm, q_cmd)[:3, :3]
            lags, contact = [], None                             # (height before the step, how far it fell short)

            # Settle over the object first: the corrections take a few commands to converge, and while they do the tip
            # overshoots and then lags, which would look like contact.
            for _ in range(6):
                xy_cmd = centre[:2] + xy_bias
                sol, miss = self._solve_fixed_hand(arm, q_cmd, (xy_cmd[0], xy_cmd[1], tip0[2] + sag), R0)
                if miss > 0.002:
                    raise SkillError(R.NOT_REACHABLE, f"the hand cannot reach over the object's centre at this angle ({miss * 1000:.0f} mm off)")
                q_cmd = sol
                self._joints_to(goal_handle, self.arm_ctl[arm], joints, [sol[j] for j in joints], 0.35, bus, f"{arm}_arm_controller")
                time.sleep(self.touch_settle)
                tip_now = self._tip_in_base(arm)
                err = np.append(centre[:2], tip0[2]) - tip_now
                sag = float(np.clip(sag + err[2] * 0.7, -0.03, 0.03))
                xy_bias = np.clip(xy_bias + err[:2] * 0.7, -0.02, 0.02)
                if np.linalg.norm(err) < 0.0015:
                    break
            z_prev = tip_now[2]
            prev_load = self._load(arm, 0.3)
            while z_prev > floor + 0.0005:
                z_goal = max(z_prev - step, floor)
                z_cmd = z_goal + sag
                xy_cmd = centre[:2] + xy_bias
                sol, miss = self._solve_fixed_hand(arm, q_cmd, (xy_cmd[0], xy_cmd[1], z_cmd), R0)
                if miss > 0.002:
                    raise SkillError(R.NOT_REACHABLE, f"the hand cannot go lower at this angle (z {z_cmd:.3f}, {miss * 1000:.0f} mm off)")
                q_cmd = sol
                self._joints_to(goal_handle, self.arm_ctl[arm], joints, [sol[j] for j in joints], 0.35, bus, f"{arm}_arm_controller")
                time.sleep(self.touch_settle)
                tip_now = self._tip_in_base(arm)
                z_now = tip_now[2]
                load = self._load(arm)
                moved, wanted = z_prev - z_now, z_prev - z_goal
                sag = float(np.clip(sag + (z_goal - z_now) * 0.7, -0.03, 0.03))
                xy_bias = np.clip(xy_bias + (centre[:2] - tip_now[:2]) * 0.7, -0.02, 0.02)
                dload = float(np.max(np.abs(load - prev_load)))
                # The servos stick and slip on small steps (a step can fall 1.5 mm short in free air and catch up on
                # the next), so the shortfall is summed with its sign, and only near the expected top: higher up, only
                # a load jump counts.
                lags = (lags + [(z_prev, wanted - moved, moved)])[-3:] if z_prev <= top + self.touch_early else []
                # and on contact the tip nearly stops: free air has single slow steps, not two in a row
                stopped = len(lags) == 3 and all(m < self.stall_move for _, _, m in lags[1:])
                lag = sum(d for _, d, _ in lags) if stopped else 0.0
                fb.tool_z, fb.load_change = float(z_now), dload
                goal_handle.publish_feedback(fb)
                self.get_logger().info(f"touch: goal {z_goal:.4f} cmd {z_cmd:.4f} tip {z_now:.4f} moved {moved * 1000:.1f}/{wanted * 1000:.1f} mm, "
                                       f"{np.linalg.norm(tip_now[:2] - centre[:2]) * 1000:.1f} mm beside, "
                                       f"load {np.round(load, 3).tolist()} change {dload:.3f}")
                by = [n for n, hit in (("stall", lag >= self.stall_lag), ("load", dload > self.load_jump)) if hit]
                if by:
                    # the tip met the object where it first fell behind, not where the lag added up
                    first = next((z for z, d, _ in lags if d > 0.0005), z_now) if "stall" in by else z_now
                    contact = (first, "+".join(by))
                    break
                z_prev, prev_load = z_now, load
            if contact is None:
                raise SkillError(R.NOT_FOUND, f"no contact down to {floor:.3f} m ({(top - floor) * 1000:.0f} mm below the expected top)")
            result.contact_z, result.sensed_by = float(contact[0]), contact[1]
            fb.phase = "contact"
            goal_handle.publish_feedback(fb)
            off = contact[0] - top
            if off > self.touch_early:
                raise SkillError(R.COLLISION, f"contact {off * 1000:.0f} mm above the object's top ({contact[1]}): something is in the way")
            beside = np.linalg.norm(tip_now[:2] - centre[:2]) * 1000
            if off < -self.touch_late:
                raise SkillError(R.LOST_OBJECT, f"contact {-off * 1000:.0f} mm below the object's top ({contact[1]}, {beside:.0f} mm "
                                                "beside its centre): the tool point probably slid off its side and pushed it")
            result.result.message = f"contact {off * 1000:+.0f} mm from the expected top, {beside:.0f} mm beside its centre, sensed by {contact[1]}"
        except SkillError as e:
            if e.code == R.SAFETY_STOP:
                retreat = False
            raise
        finally:
            try:
                if retreat:
                    fb.phase = "retreating"
                    goal_handle.publish_feedback(fb)
                    self._joints_to(None, self.arm_ctl[arm], joints, start, 1.0, bus, f"{arm}_arm_controller")
            finally:
                self.destroy_subscription(load_sub)
                self._release([bus])

    def _locate_in_wrist(self, goal_handle, arm, prompt, size, prior, timeout=30.0, yaw=None):
        """The object's centre (base frame) and yaw measured by the arm's wrist camera; with `yaw`, only x and y are
        measured (the height from the prior)."""
        if not self.locate.wait_for_service(timeout_sec=3.0):
            raise SkillError(R.FAILED, "the object perception service (/perception/locate_in_wrist) is not running")
        req = LocateInWrist.Request(camera=arm, prompt=prompt, size_mm=float(size) * 1000.0, frames=self.align_frames,
                                    prior=Point(x=float(prior[0]), y=float(prior[1]), z=float(prior[2])),
                                    fix_height_yaw=yaw is not None, prior_yaw=float(yaw or 0.0))
        res = self._wait(self.locate.call_async(req), timeout, goal_handle, guard=False)
        if not res.success:
            if res.code in ("NO_DET", "NO_MASK", "NO_FIT"):
                raise SkillError(R.LOST_OBJECT, f"the {arm} wrist camera does not see '{prompt}' ({res.code})")
            raise SkillError(R.FAILED, f"perception: {res.code}")
        p = res.pose.position
        return np.array([p.x, p.y, p.z]), geo.yaw_of_matrix(geo.pose_to_matrix(res.pose)[:3, :3]), res

    def _hold_tip(self, goal_handle, arm, joints, bus, q_cmd, R0, target, tries=5, tol=0.0007):
        """Put the tool point at `target` (base frame) with the hand's orientation R0, correcting by the encoders."""
        bias = np.zeros(3)
        tip_now = self._tip_in_base(arm)
        for _ in range(tries):
            sol, miss = self._solve_fixed_hand(arm, q_cmd, tuple(np.asarray(target) + bias), R0)
            if miss > 0.002:
                raise SkillError(R.NOT_REACHABLE, f"the hand cannot reach {np.round(target, 3).tolist()} at this angle "
                                                  f"({miss * 1000:.0f} mm off)")
            q_cmd = sol
            self._joints_to(goal_handle, self.arm_ctl[arm], joints, [sol[j] for j in joints], 0.4, bus, f"{arm}_arm_controller")
            time.sleep(self.touch_settle)
            tip_now = self._tip_in_base(arm)
            err = np.asarray(target) - tip_now
            if np.linalg.norm(err) < tol:
                break
            bias = np.clip(bias + err * 0.7, -0.03, 0.03)
        return q_cmd, tip_now

    def align(self, goal_handle, result):
        g = goal_handle.request
        if g.arm not in ("left", "right"):
            raise SkillError(R.FAILED, "arm must be left or right")
        arm, group = g.arm, f"{g.arm}_arm"
        size = g.object.size_m or 0.028
        prior = self._point_in(BASE_FRAME, g.object.pose)
        tol = g.tolerance_m or self.align_tol
        rounds = g.max_steps or self.align_steps
        tip = self._tip_in_base(arm)
        if np.linalg.norm(tip[:2] - prior[:2]) > 0.03 or tip[2] < prior[2] + size / 2 + 0.01:
            raise SkillError(R.FAILED, "the tool point is not above the object: approach first")
        self._require_safe()
        bus = motion.GROUP_BUS[group]
        self._claim("align", [bus])
        joints = motion.GROUP_JOINTS[group]
        fb = Align.Feedback(phase="opening")
        goal_handle.publish_feedback(fb)
        try:
            # the moving jaw would hide the object from the wrist camera
            self._joints_to(goal_handle, self.gripper_ctl[arm], [f"{arm}_arm_gripper_joint"], [self.gripper_open], 0.8, bus,
                            f"{arm}_gripper_controller")
            q_cmd = {j: self.joints[j] for j in joints}
            R0 = self._fk(arm, q_cmd)[:3, :3]
            height = float(tip[2])
            if g.height_m > 0.0:
                # measure at the working height: lowering after the last check would add the arm's sag, which changes
                # with the pose and which the encoders do not see
                fb.phase = "lowering"
                goal_handle.publish_feedback(fb)
                work = prior[2] + size / 2.0 + max(g.height_m, self.align_min_height)
                for z in list(np.arange(height, work, -0.01)[1:]) + [work]:
                    q_cmd, tip = self._hold_tip(goal_handle, arm, joints, bus, q_cmd, R0, (tip[0], tip[1], z), tries=2)
                height = work
            # Over the object, the claw hides most of it from the wrist camera. Measure from beside it instead: the tip
            # shifted toward the image's left, so the object shows whole to the right of the claw. The object's centre
            # and the tip both come through the arm's kinematics, a few centimetres apart: their errors cancel.
            cam = self._lookup(BASE_FRAME, f"{arm}_arm_wrist_camera_optical_frame")[:3, 0]
            side = np.array([cam[0], cam[1]]) / max(np.linalg.norm(cam[:2]), 1e-6)

            def measure(target_xy, what):
                nonlocal q_cmd
                fb.phase = "moving"
                goal_handle.publish_feedback(fb)
                view = np.asarray(target_xy) - self.align_view * side
                q_cmd, _ = self._hold_tip(goal_handle, arm, joints, bus, q_cmd, R0, (view[0], view[1], height))
                fb.phase = "measuring"
                goal_handle.publish_feedback(fb)
                time.sleep(0.3)
                centre, yaw, m = self._locate_in_wrist(goal_handle, arm, g.object.prompt, size, prior)
                self.get_logger().info(f"align: {what}: object at {np.round(centre * 1000, 1).tolist()} mm, spread "
                                       f"{m.spread_m * 1000:.1f} mm, rms {m.rms_px:.1f} px, visible {m.visible:.2f}")
                return centre, yaw

            check, yaw = measure(prior[:2], "first look")
            target, steps = check[:2].copy(), 0
            while True:
                q_cmd, at = self._hold_tip(goal_handle, arm, joints, bus, q_cmd, R0, (target[0], target[1], height))
                steps += 1
                prior = check
                check, yaw = measure(target, f"check {steps}")
                off = check[:2] - at[:2]                         # the object's centre minus where the tip was over it
                fb.offset_m = float(np.linalg.norm(off))
                goal_handle.publish_feedback(fb)
                self.get_logger().info(f"align: after move {steps} the tip was {np.round(off * 1000, 1).tolist()} mm from the centre")
                if np.linalg.norm(off) <= tol or steps >= rounds:
                    break
                target = target + off
            q_cmd, at = self._hold_tip(goal_handle, arm, joints, bus, q_cmd, R0, (target[0], target[1], height))
            # Then measure where the tip ends up: the claw hides part of the object here, so only x and y are fitted,
            # the height and yaw from the looks from beside. The hand turns a little between the two poses (servo play
            # the encoders do not see), which this catches.
            final = None
            if np.linalg.norm(off) <= tol and self.align_final:
                for k in range(self.align_steps):
                    fb.phase = "measuring"
                    goal_handle.publish_feedback(fb)
                    time.sleep(0.3)
                    try:
                        here, _, m = self._locate_in_wrist(goal_handle, arm, g.object.prompt, size, check, yaw=yaw)
                    except SkillError as e:
                        if e.code != R.LOST_OBJECT:
                            raise
                        self.get_logger().info(f"align: over the object the wrist camera cannot measure it ({e}); "
                                               "keeping the result from beside it")
                        break
                    tip_now = self._tip_in_base(arm)
                    final = here[:2] - tip_now[:2]
                    self.get_logger().info(f"align: over it, the tip is {np.round(final * 1000, 1).tolist()} mm from the "
                                           f"centre (rms {m.rms_px:.1f} px, visible {m.visible:.2f})")
                    check = np.array([here[0], here[1], check[2]])
                    if np.linalg.norm(final) <= tol or k == self.align_steps - 1:
                        break
                    target = tip_now[:2] + final
                    q_cmd, at = self._hold_tip(goal_handle, arm, joints, bus, q_cmd, R0, (target[0], target[1], height))
                    steps += 1
                if final is not None:
                    off = final
            out = PoseStamped()
            out.header.frame_id = g.object.pose.header.frame_id or BASE_FRAME
            c_, s_ = math.cos(yaw), math.sin(yaw)
            M = np.eye(4)
            M[:3, :3], M[:3, 3] = [[c_, -s_, 0.0], [s_, c_, 0.0], [0.0, 0.0, 1.0]], check
            Mo = self._lookup(out.header.frame_id, BASE_FRAME) @ M
            out.pose.position = Point(x=float(Mo[0, 3]), y=float(Mo[1, 3]), z=float(Mo[2, 3]))
            o = out.pose.orientation
            o.x, o.y, o.z, o.w = geo.yaw_quat(geo.yaw_of_matrix(Mo[:3, :3]))
            result.object_pose = out
            result.offset_m, result.offset_x_m, result.offset_y_m = float(np.linalg.norm(off)), float(off[0]), float(off[1])
            result.steps = steps
            if np.linalg.norm(off) > tol:
                raise SkillError(R.NOT_REACHABLE, f"the claw tip was still {np.linalg.norm(off) * 1000:.1f} mm from the object's "
                                                  f"centre after {steps} moves (wrist camera)")
            result.result.message = (f"claw tip over the object's centre within {np.linalg.norm(off) * 1000:.1f} mm by the wrist "
                                     f"camera after {steps} move{'s' if steps != 1 else ''}")
        finally:
            self._release([bus])

    def _detect(self, goal_handle, prompt, label, size_m, frames, timeout=30.0):
        if not self.perception.wait_for_service(timeout_sec=3.0):
            raise SkillError(R.FAILED, "the object perception service (/perception/detect) is not running")
        req = DetectObjects.Request(prompt=prompt, label=label or prompt, size_mm=float(size_m) * 1000.0, frames=int(frames))
        res = self._wait(self.perception.call_async(req), timeout, goal_handle, guard=False)
        codes = list(res.codes)
        if not res.detections.detections:
            if {"BUSY", "BAD_PROMPT", "NO_FRAMES", "STALE_TF"} & set(codes):
                raise SkillError(R.FAILED, f"perception: {', '.join(codes)}")
            raise SkillError(R.NOT_FOUND, f"no '{prompt}' found ({', '.join(codes) or 'no detections'})")
        return res

    def _find(self, goal_handle, ref):
        """Re-detect the object a reference names: (4x4 of its centre in base_footprint, the detection). NOT_FOUND when
        nothing matches within the gate, AMBIGUOUS when more than one does."""
        expected = self._point_in(BASE_FRAME, ref.pose)
        res = self._detect(goal_handle, ref.prompt, ref.prompt, ref.size_m, 0)
        gate = ref.gate_m or self.gate
        found = []
        for d in res.detections.detections:
            T = self._lookup(BASE_FRAME, d.header.frame_id or res.detections.header.frame_id)
            M = T @ geo.pose_to_matrix(d.bbox.center)
            found.append((float(np.linalg.norm(M[:2, 3] - expected[:2])), M, d))
        near = sorted([f for f in found if f[0] <= gate], key=lambda f: f[0])
        if not near:
            closest = min(f[0] for f in found)
            raise SkillError(R.NOT_FOUND, f"no '{ref.prompt}' within {gate * 100:.0f} cm of the reference (closest {closest * 100:.0f} cm)")
        if len(near) > 1:
            raise SkillError(R.AMBIGUOUS, f"{len(near)} '{ref.prompt}' within {gate * 100:.0f} cm of the reference")
        return near[0][1], near[0][2]

    def detect(self, goal_handle, result):
        g = goal_handle.request
        fb = Detect.Feedback(phase="detecting")
        goal_handle.publish_feedback(fb)
        res = self._detect(goal_handle, g.prompt, g.label, g.size_m, g.frames)
        out = Detection3DArray()
        out.header = res.detections.header
        try:                                                     # map when localised
            T = self._lookup("map", res.detections.header.frame_id, timeout=0.2)
            out.header.frame_id = "map"
        except SkillError:
            T = None
        for d in res.detections.detections:
            if T is not None:
                M = T @ geo.pose_to_matrix(d.bbox.center)
                p = d.bbox.center.position
                p.x, p.y, p.z = (float(v) for v in M[:3, 3])
                yaw = geo.yaw_of_matrix(M[:3, :3])
                o = d.bbox.center.orientation
                o.x, o.y, o.z, o.w = geo.yaw_quat(yaw)
                if d.results:
                    d.results[0].pose.pose = d.bbox.center
                d.header.frame_id = "map"
            out.detections.append(d)
        result.detections = out
        result.heights_m = list(res.heights_m)
        result.result.message = f"{len(out.detections)} found, poses in {out.header.frame_id}"

    def move_arm(self, goal_handle, result):
        g = goal_handle.request
        if g.arm not in ("left", "right"):
            raise SkillError(R.FAILED, "arm must be left or right")
        fb = MoveArm.Feedback(phase="planning")
        goal_handle.publish_feedback(fb)
        if g.named_position:
            entry = motion.load_positions(self.positions_file).get(g.named_position)
            if entry is None:
                raise SkillError(R.NOT_FOUND, f"no saved position '{g.named_position}'")
            group = entry["group"]
            if not group.startswith(g.arm):
                raise SkillError(R.FAILED, f"'{g.named_position}' belongs to {group}, not the {g.arm} arm")
            request = motion.joint_goal_request(group, entry["joints"], g.scaling)
        elif g.tool_point:
            if not g.point.header.frame_id:
                raise SkillError(R.FAILED, "tool_point needs a point with a frame")
            target = self._point_in(BASE_FRAME, g.point)
            roll = {f"{g.arm}_arm_wrist_roll_joint": (self.camera_up_roll[g.arm], self.roll_tol)}

            def moving(phase):
                fb.phase = phase
                goal_handle.publish_feedback(fb)
            if g.table_z > 0.0:
                self._near_table(g.arm, g.table_z, True)
            try:
                residual = self._move_tip("move_arm", goal_handle, g.arm, target, g.scaling, feedback=moving, joints=roll)
            finally:
                if g.table_z > 0.0:
                    self._near_table(g.arm, g.table_z, False)
            result.result.message = f"{g.arm} tool point at the point, {residual * 1000:.0f} mm by the joint encoders"
            return
        else:
            group = f"{g.arm}_arm"
            if not g.point.header.frame_id:
                raise SkillError(R.FAILED, "neither a named position nor a point with a frame")
            request = motion.position_goal_request(group, BASE_FRAME, self._point_in(BASE_FRAME, g.point), g.scaling)
        def moving(phase):
            fb.phase = phase
            goal_handle.publish_feedback(fb)
        self._move_group("move_arm", goal_handle, request, group, g.timeout_s or None, feedback=moving)
        result.result.message = f"{group} at {g.named_position or 'the point'}"

    def approach(self, goal_handle, result):
        g = goal_handle.request
        if g.arm not in ("left", "right"):
            raise SkillError(R.FAILED, "arm must be left or right")
        ref = g.object
        fb = Approach.Feedback(phase="detecting")
        goal_handle.publish_feedback(fb)
        M, d = self._find(goal_handle, ref)
        top = M[2, 3] + d.bbox.size.z / 2.0
        target = (M[0, 3], M[1, 3], top + (g.height_m or self.approach_height))
        fb.phase = "planning"
        goal_handle.publish_feedback(fb)

        def moving(phase):
            fb.phase = phase
            goal_handle.publish_feedback(fb)
        table_z = M[2, 3] - d.bbox.size.z / 2.0
        self._near_table(g.arm, table_z, True)
        try:
            roll = {f"{g.arm}_arm_wrist_roll_joint": (self.camera_up_roll[g.arm], self.roll_tol)}
            residual = self._move_tip("approach", goal_handle, g.arm, target, g.scaling, feedback=moving, joints=roll)
        finally:
            self._near_table(g.arm, table_z, False)
        out = PoseStamped()
        out.header.frame_id = ref.pose.header.frame_id or BASE_FRAME
        Mo = self._lookup(out.header.frame_id, BASE_FRAME) @ M
        out.pose.position = Point(x=float(Mo[0, 3]), y=float(Mo[1, 3]), z=float(Mo[2, 3]))
        o = out.pose.orientation
        o.x, o.y, o.z, o.w = geo.yaw_quat(geo.yaw_of_matrix(Mo[:3, :3]))
        result.object_pose = out
        above = (self._lookup(BASE_FRAME, f"{g.arm}_arm_wrist_camera_link")[2, 3]
                 - self._lookup(BASE_FRAME, motion.GROUP_TIP_LINK[f"{g.arm}_arm"])[2, 3])
        result.result.message = (f"{g.arm} claw tip {target[2] - top:.3f} m above the object, "
                                 f"{residual * 1000:.0f} mm from the goal by the joint encoders, wrist camera "
                                 f"{abs(above) * 100:.0f} cm {'above' if above > 0 else 'below'} the hand")

    # ---- grasp and place ----
    ARM4 = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex")
    # reaching postures (shoulder lift, elbow, wrist flex) to start the claw IK from, besides the current joints
    POSTURES = ((0.73, -0.96, -1.34), (1.0, -1.2, 1.0), (2.0, -1.8, -1.7), (1.3, -2.4, -0.4), (0.15, -0.2, -1.6),
                (1.5, -1.5, 0.0))

    def _arm_chain(self, arm):
        """(URDF chain base_footprint -> gripper link, {joint: (lower, upper)}), cached per robot description."""
        if self.urdf is None:
            raise SkillError(R.FAILED, "no robot description yet")
        cached = self._chains.get(arm)
        if cached is None or cached[0] is not self.urdf:
            names = [f"{arm}_arm_{j}_joint" for j in (*self.ARM4, "wrist_roll")]
            info = geo.joint_info(self.urdf, names)
            cached = (self.urdf, geo.chain(self.urdf, BASE_FRAME, motion.GROUP_TIP_LINK[f"{arm}_arm"]),
                      {n: (info[n]["lower"], info[n]["upper"]) for n in names})
            self._chains[arm] = cached
        return cached[1], cached[2]

    def _grasp_offset(self, arm, size):
        """Where a held object's centre is in the gripper link frame. The claw points along the link's -y and the moving
        jaw closes along +x onto the fixed jaw, whose inner face is at x = grasp_fixed_jaw_x. The object sits
        grasp_side_gap off the fixed jaw before closing, with the claw tips grasp_tip_clear above its bottom (or, for an
        object taller than the jaws, gripped grasp_max_depth down from its top)."""
        tip_rel = max(-size / 2.0 + self.grasp_tip_clear, size / 2.0 - self.grasp_depth)    # tip height - centre height
        return np.array([self.fixed_jaw_x[arm] - size / 2.0 - self.grasp_gap, float(self.tip[arm][1]) - tip_rel, 0.0])

    def _claw_ik(self, arm, G, target, lean, roll, seed, iterations=80):
        """Shoulder pan, lift, elbow and wrist flex putting gripper-link point G at `target` (base frame) with the claw
        `lean` rad from straight down, wrist roll held at `roll`. The arm's links move in one vertical plane, so position
        and the claw's angle from vertical are four conditions for four joints. Damped least squares on the URDF chain.
        Returns (joints with the roll, position error m, the claw's angle from down rad, claw direction)."""
        ch, lim = self._arm_chain(arm)
        names = [f"{arm}_arm_{j}_joint" for j in self.ARM4]
        q = {n: float(seed.get(n, 0.0)) for n in names}
        q[f"{arm}_arm_wrist_roll_joint"] = float(roll)
        target = np.asarray(target, float)
        c = math.cos(lean)

        def resid(qd):
            T = geo.chain_fk(ch, qd)
            return np.append(T[:3, :3] @ G + T[:3, 3] - target, 0.1 * (c - T[2, 1]))   # claw = -y, claw_z = -cos(lean)

        for _ in range(iterations):
            r = resid(q)
            if float(np.linalg.norm(r)) < 2e-5:
                break
            J = np.zeros((4, 4))
            for k, n in enumerate(names):
                qd = dict(q)
                qd[n] += 1e-6
                J[:, k] = (resid(qd) - r) / 1e-6
            dq = np.clip(-np.linalg.solve(J.T @ J + 1e-5 * np.eye(4), J.T @ r), -0.3, 0.3)
            for k, n in enumerate(names):
                q[n] = float(np.clip(q[n] + dq[k], *lim[n]))
        T = geo.chain_fk(ch, q)
        claw = -T[:3, 1]
        return (q, float(np.linalg.norm(T[:3, :3] @ G + T[:3, 3] - target)),
                math.acos(max(-1.0, min(1.0, -float(claw[2])))), claw)

    def _outward(self, arm, target):
        """Horizontal unit vector from the arm's shoulder towards the target (base frame)."""
        sh = self._lookup(BASE_FRAME, f"{arm}_arm_shoulder_link")[:3, 3]
        v = np.array([target[0] - sh[0], target[1] - sh[1], 0.0])
        n = float(np.linalg.norm(v))
        return v / n if n > 1e-6 else np.array([1.0, 0.0, 0.0])

    def _claw_solve(self, arm, G, target, roll, lean=None):
        """Joints for G at `target` with the claw straight down if the arm reaches that way, else leaning outward (away
        from the shoulder) a little more at a time up to grasp_max_lean; with `lean` given, only that. (joints, lean)."""
        ch, lim = self._arm_chain(arm)
        names = [f"{arm}_arm_{j}_joint" for j in self.ARM4]
        out = self._outward(arm, target)
        sh = self._lookup(BASE_FRAME, f"{arm}_arm_shoulder_link")[:3, 3]
        cur = {n: float(self.joints.get(n, 0.0)) for n in names}
        reach = dict(zip(names[1:], self.POSTURES[1]))

        def wrist_az(pan):
            v = geo.chain_fk(ch, {**reach, names[0]: pan})[:2, 3] - sh[:2]
            return math.atan2(v[1], v[0])

        def wrap(a):
            return (a + math.pi) % (2 * math.pi) - math.pi
        # the pan that turns the arm's plane through the target, from how the wrist's azimuth follows the pan
        p0 = cur[names[0]]
        slope = wrap(wrist_az(p0 + 0.1) - wrist_az(p0)) / 0.1
        pan = p0 + wrap(math.atan2(out[1], out[0]) - wrist_az(p0)) / slope if abs(slope) > 0.1 else p0
        pan = float(np.clip(pan, *lim[names[0]]))
        seeds = [cur] + [{names[0]: pan, **dict(zip(names[1:], p))} for p in self.POSTURES]
        leans = [lean] if lean is not None else [0.0] + [self.max_lean * f for f in (0.33, 0.66, 1.0)]
        best = math.inf
        for ln in leans:
            for s in seeds:
                q, err, got, claw = self._claw_ik(arm, G, target, ln, roll, s)
                best = min(best, err)
                if err < 0.002 and abs(got - ln) < 0.02 and (ln < 0.03 or float(claw @ out) > 0.0):
                    return q, got
        raise SkillError(R.NOT_REACHABLE, f"out of reach with the claw down or leaning out up to "
                                          f"{math.degrees(self.max_lean):.0f} deg ({best * 1000:.0f} mm short)")

    def _jaw_roll(self, arm, q, dirs):
        """The wrist roll that turns the jaws' closing axis (gripper link x) onto one of the directions `dirs` (either
        sense), the one nearest the current roll and inside its limits. Rolling turns x about the claw axis (-y):
        x(r0 + t) = cos(t) x0 + sin(t) x90."""
        ch, lim = self._arm_chain(arm)
        rj = f"{arm}_arm_wrist_roll_joint"
        r0 = q[rj]
        x0 = geo.chain_fk(ch, q)[:3, 0]
        x90 = geo.chain_fk(ch, {**q, rj: r0 + math.pi / 2})[:3, 0]
        best = None
        for h in dirs:
            for s in (1.0, -1.0):
                t = math.atan2(s * float(h @ x90), s * float(h @ x0))
                for k in (-1, 0, 1):
                    r = r0 + t + 2 * math.pi * k
                    if lim[rj][0] <= r <= lim[rj][1] and (best is None or abs(r - r0) < abs(best - r0)):
                        best = r
        return r0 if best is None else best

    def _down_solution(self, arm, G, target, yaw=None):
        """Joints for G at `target`, claw down or leaning out. With `yaw` (an object's, base frame) the jaws are also
        turned square to the object's faces; with the claw leaning they close across the lean instead, the only
        horizontal direction square to the claw. Without `yaw` the wrist roll stays where it is. (joints, lean)."""
        rj = f"{arm}_arm_wrist_roll_joint"
        roll = float(self.joints.get(rj, 0.0)) if yaw is None else self.camera_up_roll[arm]
        q, lean = self._claw_solve(arm, G, target, roll)
        if yaw is None:
            return q, lean
        for _ in range(2):                                   # G is off the roll axis: rolling moves it, so solve again
            if lean > 0.03:
                out = self._outward(arm, target)
                dirs = [np.array([-out[1], out[0], 0.0])]
            else:
                dirs = [np.array([math.cos(yaw), math.sin(yaw), 0.0]), np.array([-math.sin(yaw), math.cos(yaw), 0.0])]
            q, lean = self._claw_solve(arm, G, target, self._jaw_roll(arm, q, dirs))
        return q, lean

    def _claw_path(self, arm, G, start, end, roll, lean, steps, partial=False):
        """Joints along the straight line start -> end (G's path), claw angle and roll held. partial: stop where the
        line leaves the arm's reach instead of failing."""
        names = [f"{arm}_arm_{j}_joint" for j in self.ARM4]
        seed = {n: float(self.joints.get(n, 0.0)) for n in names}
        path = []
        for s in np.linspace(0.0, 1.0, steps + 1)[1:]:
            q, err, _, _ = self._claw_ik(arm, G, np.asarray(start) + s * (np.asarray(end) - np.asarray(start)), lean, roll, seed)
            if err > 0.003:
                if partial:
                    break
                raise SkillError(R.NOT_REACHABLE, f"the straight path leaves the arm's reach ({err * 1000:.0f} mm off)")
            path.append(q)
            seed = q
        return path

    def _measured_point(self, arm, G):
        """Where G is by the joint encoders (base frame)."""
        ch, _ = self._arm_chain(arm)
        T = geo.chain_fk(ch, self.joints)
        return T[:3, :3] @ G + T[:3, 3]

    def _gripper_to(self, goal_handle, arm, position, duration=0.8):
        self._joints_to(goal_handle, self.grip_ctl[arm], [f"{arm}_arm_gripper_joint"], [position], duration,
                        motion.GROUP_BUS[f"{arm}_gripper"], f"{arm}_gripper_controller")

    def _arm_path(self, goal_handle, arm, path, dt):
        joints = motion.GROUP_JOINTS[f"{arm}_arm"]
        self._joints_path(goal_handle, self.arm_ctl[arm], joints, [[q[j] for j in joints] for q in path], dt,
                          f"{arm}_arm_controller")

    def _down_to(self, skill, goal_handle, arm, G, target, q, lean, scaling, fb, descend=True):
        """Move G above `target` (back along the claw by grasp_pre_height) with MoveIt, correct for the sag there, then
        come straight down along the claw. Returns the offset added to targets for the sag (base frame)."""
        group = f"{arm}_arm"
        rj = f"{arm}_arm_wrist_roll_joint"
        ch, _ = self._arm_chain(arm)
        claw = -geo.chain_fk(ch, q)[:3, 1]
        pre = np.asarray(target) - claw * self.grasp_pre if descend else np.asarray(target)
        q_pre, _, _, _ = self._claw_ik(arm, G, pre, lean, q[rj], q)
        fb.phase = "above"
        goal_handle.publish_feedback(fb)
        self._move_group(skill, goal_handle, motion.joint_goal_request(group, q_pre, scaling), group)
        bus = motion.GROUP_BUS[group]
        self._claim(skill, [bus])
        try:
            offset = np.zeros(3)
            for _ in range(2):                                # the servos stop short under gravity: aim past it
                time.sleep(0.4)
                err = pre - self._measured_point(arm, G)
                self.get_logger().info(f"{skill}: {np.round(err * 1000).astype(int).tolist()} mm short above the target")
                if float(np.linalg.norm(err)) < 0.003:
                    break
                offset = offset + err
                q_pre, e, _, _ = self._claw_ik(arm, G, pre + offset, lean, q[rj], q_pre)
                if e > 0.003:
                    break
                self._arm_path(goal_handle, arm, [q_pre], 0.6)
            if descend:
                fb.phase = "descending"
                goal_handle.publish_feedback(fb)
                path = self._claw_path(arm, G, pre + offset, np.asarray(target) + offset, q[rj], lean,
                                       max(2, int(self.grasp_pre / 0.02)))
                self._arm_path(goal_handle, arm, path, 0.35)
                time.sleep(0.3)
        finally:
            self._release([bus])
        return offset, claw

    def _lift(self, goal_handle, arm, G, start, height, roll, lean, partial=False):
        """Straight up by `height`; partial: as far up as the arm reaches (after letting go, any clearance will do)."""
        bus = motion.GROUP_BUS[f"{arm}_arm"]
        self._claim("lift", [bus])
        try:
            path = self._claw_path(arm, G, start, np.asarray(start) + [0.0, 0.0, height], roll, lean,
                                   max(2, int(height / 0.02)), partial)
            if path:
                self._arm_path(goal_handle, arm, path, 0.3)
        finally:
            self._release([bus])

    def grasp(self, goal_handle, result):
        g = goal_handle.request
        arm = g.arm
        if arm not in ("left", "right"):
            raise SkillError(R.FAILED, "arm must be left or right")
        gj, rj = f"{arm}_arm_gripper_joint", f"{arm}_arm_wrist_roll_joint"
        fb = Grasp.Feedback(phase="detecting")
        goal_handle.publish_feedback(fb)
        M, d = self._find(goal_handle, g.object)
        size = float(g.object.size_m or d.bbox.size.z or self.grasp_size)
        G = self._grasp_offset(arm, size)
        centre = M[:3, 3].copy()
        q, lean = self._down_solution(arm, G, centre, yaw=geo.yaw_of_matrix(M[:3, :3]))
        self._require_safe()
        fb.phase = "opening"
        goal_handle.publish_feedback(fb)
        self._gripper_to(goal_handle, arm, self.grip_open)
        offset, _ = self._down_to("grasp", goal_handle, arm, G, centre, q, lean, g.scaling, fb)
        fb.phase = "closing"
        goal_handle.publish_feedback(fb)
        self._gripper_to(goal_handle, arm, self.grip_close, 1.0)
        time.sleep(0.6)
        result.gripper_position = float(self.joints.get(gj, float("nan")))
        result.claw_lean_deg = math.degrees(lean)
        if not result.gripper_position <= self.grip_holding_max:
            self._gripper_to(goal_handle, arm, self.grip_open)
            raise SkillError(R.LOST_OBJECT, f"the gripper closed to {result.gripper_position:+.2f} rad: nothing between the jaws")
        fb.phase = "lifting"
        goal_handle.publish_feedback(fb)
        self._lift(goal_handle, arm, G, centre + offset, g.lift_m or self.grasp_lift, q[rj], lean)
        time.sleep(0.3)
        now = float(self.joints.get(gj, float("nan")))
        if not now <= self.grip_holding_max:
            raise SkillError(R.LOST_OBJECT, f"dropped while lifting (gripper at {now:+.2f} rad)")
        out = PoseStamped()
        out.header.frame_id = g.object.pose.header.frame_id or BASE_FRAME
        Mo = self._lookup(out.header.frame_id, BASE_FRAME) @ M
        out.pose.position = Point(x=float(Mo[0, 3]), y=float(Mo[1, 3]), z=float(Mo[2, 3]))
        o = out.pose.orientation
        o.x, o.y, o.z, o.w = geo.yaw_quat(geo.yaw_of_matrix(Mo[:3, :3]))
        result.object_pose = out
        result.result.message = (f"{arm} gripper holding it at {result.gripper_position:+.2f} rad, claw "
                                 f"{result.claw_lean_deg:.0f} deg from straight down")

    def place(self, goal_handle, result):
        g = goal_handle.request
        arm = g.arm
        if arm not in ("left", "right"):
            raise SkillError(R.FAILED, "arm must be left or right")
        given = [bool(g.location), bool(g.object.prompt), bool(g.point.header.frame_id)]
        if sum(given) != 1:
            raise SkillError(R.FAILED, "place needs exactly one of location, object or point")
        size = float(g.held_size_m or self.grasp_size)
        G = self._grasp_offset(arm, size)
        fb = Place.Feedback(phase="detecting")
        goal_handle.publish_feedback(fb)
        drop = False
        if g.location:
            p = self.places.get((g.location, arm))
            if p is None or not any(p):
                raise SkillError(R.NOT_FOUND, f"no place '{g.location}' for the {arm} arm (place_{g.location}_{arm})")
            centre, drop = np.array(p), True
        elif g.object.prompt:
            M, d = self._find(goal_handle, g.object)
            half = np.array([d.bbox.size.x, d.bbox.size.y]) / 2.0
            sh = self._lookup(BASE_FRAME, f"{arm}_arm_shoulder_link")[:3, 3]
            # the point of the object's top face nearest the shoulder, place_inset in from its edges
            local = (M[:3, :3].T @ (np.array([sh[0], sh[1], M[2, 3]]) - M[:3, 3]))[:2]
            local = np.clip(local, -np.maximum(half - self.place_inset, 0.0), np.maximum(half - self.place_inset, 0.0))
            centre = M[:3, :3] @ np.array([local[0], local[1], 0.0]) + M[:3, 3]
            centre[2] = M[2, 3] + d.bbox.size.z / 2.0 + size / 2.0 + self.place_gap
        else:
            centre = self._point_in(BASE_FRAME, g.point)
        q, lean = self._down_solution(arm, G, centre)
        self._require_safe()
        offset, _ = self._down_to("place", goal_handle, arm, G, centre, q, lean, g.scaling, fb, descend=not drop)
        fb.phase = "releasing"
        goal_handle.publish_feedback(fb)
        self._gripper_to(goal_handle, arm, self.grip_open)
        time.sleep(0.4)
        fb.phase = "lifting"
        goal_handle.publish_feedback(fb)
        self._lift(goal_handle, arm, G, centre + offset, self.grasp_lift, q[f"{arm}_arm_wrist_roll_joint"], lean, partial=True)
        result.placed_at.header.frame_id = BASE_FRAME
        result.placed_at.point = Point(x=float(centre[0]), y=float(centre[1]), z=float(centre[2]))
        result.result.message = (f"released {'over' if drop else 'on'} {g.location or g.object.prompt or 'the point'}, claw "
                                 f"{math.degrees(lean):.0f} deg from straight down")


def main():
    rclpy.init()
    node = SkillServer()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
