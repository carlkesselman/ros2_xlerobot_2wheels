#!/usr/bin/env python3
"""The base's watchdog: holds twist_mux's e-stop lock (/e_stop) while the robot's joint states are missing.

It listens to /dynamic_joint_states only for its rate. When nothing has come for WATCHDOG_TIMEOUT_S the control
loop is not running, or not reaching us, so the wheels must not be commanded; the lock clears by itself once the
states are back. The skills and the executive stop on /e_stop too.

Servo temperature and stall are servo_guard's job (servo_guard.py), which holds or cuts the servos concerned
whatever commands them. See ARCHITECTURE §4.4.
"""

import rclpy
from rclpy.node import Node
from control_msgs.msg import DynamicJointState
from std_msgs.msg import Bool

WATCHDOG_TIMEOUT_S = 0.25  # tighter than upstream's 500ms host watchdog


class SafetySupervisor(Node):
    def __init__(self):
        super().__init__("xlerobot_safety_supervisor")
        self.estop_pub = self.create_publisher(Bool, "e_stop", 10)
        self.create_subscription(
            DynamicJointState, "dynamic_joint_states", self.on_dynamic_joint_states, 10)
        self.last_msg_time = None
        self.estop_latched = False
        self.create_timer(0.1, self.check_watchdog)
        self.get_logger().info("safety supervisor up, watchdog %.2fs" % WATCHDOG_TIMEOUT_S)

    def on_dynamic_joint_states(self, msg: DynamicJointState):
        self.last_msg_time = self.get_clock().now()

    def check_watchdog(self):
        # twist_mux's estop lock (timeout: 0.0) never expires on its own -
        # it only changes on a new message. Publish current health on every
        # tick, not just on the trip, so a recovered joint_states stream
        # actually clears the lock instead of leaving it stuck forever.
        if self.last_msg_time is None:
            return
        age = (self.get_clock().now() - self.last_msg_time).nanoseconds / 1e9
        stale = age > WATCHDOG_TIMEOUT_S
        if stale and not self.estop_latched:
            self.get_logger().error("e-stop: no joint_states for %.2fs" % age)
        elif not stale and self.estop_latched:
            self.get_logger().info("e-stop cleared, joint_states resumed")
        self.estop_latched = stale
        self.estop_pub.publish(Bool(data=stale))


def main():
    rclpy.init()
    node = SafetySupervisor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
