#!/usr/bin/env python3
"""The head camera follows the Viture glasses: turn your head and the robot's head turns with it.

A clutch, like lifting a mouse. Hold follow_button (L1 on the 8BitDo, L / LB elsewhere) and the robot's head follows
how far your head has turned since you pressed it, from wherever the robot's head was then. Let go and it stays
where it is, so you can look down at the leader arms, or turn back to face forward, without the robot's head moving.
Press again to carry on from there. With follow_mode toggle a press starts following and the next press stops it.
While it isn't following, nothing is sent, so the d-pad (head_teleop) and anything else still point the head.

The glasses' orientation comes from their own IMU fusion over USB (viture_imu.py; it needs the udev rule in
docs/operator-station.md): their yaw turns the head's pan and their pitch its tilt, and roll (tilting your head
sideways) does nothing. gain scales both (1: the robot's head turns as far as yours). The targets are clamped to the
joints' limits from /robot_description, and pan further to pan_limit_deg either side: the URDF allows +-183 deg, but
on 2026-12-28 the pan stalled near 123 deg, short of a 136 deg target built up over several clutches, and servo_guard
held the head. They go to
/head_controller/joint_trajectory as single points, like head_teleop's.

Starting to follow releases a servo_guard hold, but only one on the head alone (it sends servo_guard "reset", as
leader_arms does when the arms engage): pressing the follow button is the operator taking the head back. A hold on
an arm is left for the leader arms' engage.

/glasses_head/status (latched String, JSON) says whether the glasses are streaming and whether it's following, for
the station viewer.

If the glasses are unplugged it says so and keeps looking for them every 2 s.
"""
import json
import math
import threading
import time
import xml.etree.ElementTree as ET

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState, Joy
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from xlerobot_teleop import viture_imu

# The follow button per joy_layout: the left shoulder button. ps: L1 on rosie's 8BitDo (joystick_ps.yaml);
# linux: LB = 6 (joystick.yaml's pad, where 4 is Y, station.launch.py's engage button); sdl: SDL GameController,
# leftshoulder = 9.
FOLLOW_BUTTON = {"ps": 4, "linux": 6, "sdl": 9}


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class GlassesHead(Node):
    def __init__(self):
        super().__init__("glasses_head")
        p = self.declare_parameter
        p("joy_layout", "ps")
        p("follow_button", -1)         # -1: from joy_layout (FOLLOW_BUTTON)
        p("follow_mode", "hold")       # hold: follow while held; toggle: a press starts, the next stops
        p("gain", 1.0)
        p("rate_hz", 30.0)
        p("smoothing", 0.4)            # 0: none; towards 1: smoother and later (exponential, per tick)
        p("deadband_deg", 0.3)         # changes smaller than this aren't sent
        # The glasses' yaw and pitch against the head's pan (+ left) and tilt (+ up); -1 flips one that comes out
        # backwards. On the Luma Pro yaw grows turning left and pitch falls looking up: the reported pitch is the
        # elevation of the IMU's -x axis, which points back out of the frame (2026-12-28, tilt came out backwards
        # with +1). Both hold whichever way the glasses' roll settles (near 0 or near 180).
        p("yaw_left_sign", 1.0)
        p("pitch_up_sign", -1.0)
        p("pan_joint", "head_pan_joint")
        p("tilt_joint", "head_tilt_joint")
        p("pan_left_sign", 1.0)        # head_teleop's: positive pan turns left, positive tilt looks up
        p("tilt_up_sign", 1.0)
        p("pan_limit_deg", 90.0)       # pan targets stay within this either side of centre (0: joint limits only)
        gp = lambda name: self.get_parameter(name).value  # noqa: E731

        layout = gp("joy_layout")
        self.button = gp("follow_button") if gp("follow_button") >= 0 else FOLLOW_BUTTON.get(layout, 4)
        self.toggle = gp("follow_mode") == "toggle"
        self.gain = gp("gain")
        self.period = 1.0 / gp("rate_hz")
        self.alpha = min(max(gp("smoothing"), 0.0), 0.95)
        self.deadband = math.radians(gp("deadband_deg"))
        self.glasses_signs = (gp("yaw_left_sign"), gp("pitch_up_sign"))
        self.joints = (gp("pan_joint"), gp("tilt_joint"))
        self.signs = (gp("pan_left_sign"), gp("tilt_up_sign"))
        self.pan_limit = math.radians(gp("pan_limit_deg"))

        self.lock = threading.Lock()
        self.angles = None             # the glasses' newest (yaw, pitch) in rad
        self.angles_time = None
        self.measured = {}
        self.limits = {}
        self.button_was = False
        self.following = False
        self.ref = None                # (yaw, pitch of the glasses, pan, tilt of the head) when following started
        self.target = None
        self.sent = None
        self.status = None
        self.guard = {}                # servo_guard's newest status

        self.pub = self.create_publisher(JointTrajectory, "/head_controller/joint_trajectory", 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status_pub = self.create_publisher(String, "/glasses_head/status", latched)
        self.create_subscription(Joy, "joy", self.on_joy, 10)
        self.create_subscription(JointState, "/joint_states", self.on_joint_states, 10)
        self.create_subscription(String, "/robot_description", self.on_description, latched)
        self.create_subscription(String, "/servo_guard/status", self.on_guard, latched)
        self.guard_pub = self.create_publisher(String, "/servo_guard/command", 10)
        self.create_timer(self.period, self.tick)
        self.reader = threading.Thread(target=self.read_imu, daemon=True)
        self.reader.start()
        self.get_logger().info(f"glasses head: button {self.button} ({'toggle' if self.toggle else 'hold'}) follows")

    # -- the glasses (reader thread)

    def read_imu(self):
        while rclpy.ok():
            try:
                imu = viture_imu.VitureImu()
            except OSError as e:
                self.get_logger().warning(f"no head tracking: {e} (unplugged, or the udev rule in "
                                       "docs/operator-station.md?)", throttle_duration_sec=30.0)
                time.sleep(2.0)
                continue
            self.get_logger().info(f"glasses: IMU on {imu.paths[0]}")
            try:
                last = time.monotonic()
                while rclpy.ok() and time.monotonic() - last < 2.0:
                    rpy = imu.read(0.5)
                    if rpy is None:
                        continue
                    last = time.monotonic()
                    with self.lock:
                        self.angles = (math.radians(rpy[2]), math.radians(rpy[1]))
                        self.angles_time = last
                self.get_logger().warning("glasses: the IMU stopped; opening them again")
            except OSError as e:
                self.get_logger().warning(f"glasses: {e}")
            try:
                imu.close()
            except OSError:
                pass
            time.sleep(1.0)

    # -- ROS

    def on_joy(self, msg):
        down = self.button < len(msg.buttons) and msg.buttons[self.button] == 1
        pressed = down and not self.button_was
        self.button_was = down
        if self.toggle:
            if pressed:
                self.set_following(not self.following)
        elif down != self.following:
            self.set_following(down)

    def set_following(self, on):
        if on:
            angles = self.glasses_angles()
            if angles is None:
                self.get_logger().warning("follow: no orientation from the glasses", throttle_duration_sec=5.0)
                return
            if not all(j in self.measured for j in self.joints):
                self.get_logger().warning("follow: no head joint states (bringup with_head:=true?)",
                                       throttle_duration_sec=5.0)
                return
            self.release_head_hold()
            pan, tilt = (self.measured[j] for j in self.joints)
            self.ref = (*angles, pan, tilt)
            self.target = [pan, tilt]
            self.sent = None
        self.following = on

    def on_guard(self, msg):
        try:
            self.guard = json.loads(msg.data)
        except ValueError:
            self.guard = {}

    def release_head_hold(self):
        held, cut = self.guard.get("held", {}), self.guard.get("cut", {})
        if set(held) == {"head_controller"} and not cut:
            self.get_logger().warning(f"follow: releasing servo_guard's head hold ({held['head_controller']})")
            self.guard_pub.publish(String(data="reset"))

    def on_joint_states(self, msg):
        for name, pos in zip(msg.name, msg.position):
            if name in self.joints:
                self.measured[name] = pos

    def on_description(self, msg):
        try:
            root = ET.fromstring(msg.data)
        except ET.ParseError:
            return
        for joint in root.iter("joint"):
            limit = joint.find("limit")
            if joint.get("name") in self.joints and limit is not None:
                self.limits[joint.get("name")] = (float(limit.get("lower")), float(limit.get("upper")))

    def glasses_angles(self):
        """The glasses' (yaw, pitch) in rad, None without a fresh reading."""
        with self.lock:
            angles, t = self.angles, self.angles_time
        if angles is None or time.monotonic() - t > 0.5:
            return None
        return angles

    def tick(self):
        angles = self.glasses_angles()
        status = {"tracking": angles is not None, "following": self.following}
        if status != self.status:
            self.status = status
            self.status_pub.publish(String(data=json.dumps(status)))
        if not self.following:
            return
        if angles is None:
            self.get_logger().warning("follow: the glasses stopped streaming; the head stays", throttle_duration_sec=5.0)
            return
        yaw0, pitch0, pan0, tilt0 = self.ref
        turned = (self.glasses_signs[0] * wrap(angles[0] - yaw0), self.glasses_signs[1] * (angles[1] - pitch0))
        want = [pan0 + self.signs[0] * self.gain * turned[0], tilt0 + self.signs[1] * self.gain * turned[1]]
        for i, joint in enumerate(self.joints):
            if joint in self.limits:
                lo, hi = self.limits[joint]
                want[i] = min(max(want[i], lo), hi)
            if i == 0 and self.pan_limit > 0:
                # never further out than pan_limit, nor than where the head was when following started (no
                # pull back the moment the button goes down)
                bound = max(self.pan_limit, abs(pan0))
                want[i] = min(max(want[i], -bound), bound)
            self.target[i] += (1.0 - self.alpha) * (want[i] - self.target[i])
        if self.sent is not None and max(abs(a - b) for a, b in zip(self.target, self.sent)) < self.deadband:
            return
        self.sent = list(self.target)
        msg = JointTrajectory()
        msg.joint_names = list(self.joints)
        point = JointTrajectoryPoint()
        point.positions = list(self.target)
        point.time_from_start.nanosec = int(2 * self.period * 1e9)
        msg.points = [point]
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = GlassesHead()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
