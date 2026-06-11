#!/usr/bin/env python3
"""
TrackingTestNode: Subclasses GlobalPlannerNode to run a continuous tracking test.
Once an object is tracked, stable and aligned, it toggles the gripper state and keeps tracking.

Key overrides vs GlobalPlannerNode:
  - _step_moving: never timeout-abort, just extend deadline
  - _advance_act: toggle gripper instead of advancing to next act
"""

import time
import rclpy
from std_msgs.msg import Bool

from .global_planner_node import GlobalPlannerNode, State


class TrackingTestNode(GlobalPlannerNode):
    def __init__(self):
        super().__init__()
        self.get_logger().info('=' * 60)
        self.get_logger().info('TRACKING TEST NODE STARTED (TEST MODE)')
        self.get_logger().info('Action sequence overridden: will track target infinitely')
        self.get_logger().info('And toggle the gripper whenever tracking is stable.')
        self.get_logger().info('=' * 60)
        self._last_toggle_time = 0.0

    def _step_moving(self):
        if time.monotonic() > self._deadline:
            self.get_logger().warning('[TEST MODE] moveTo timeout, extending deadline')
            self._deadline = time.monotonic() + self.p('move_to_timeout_sec')
        super()._step_moving()

    def _advance_act(self):
        now = time.monotonic()
        if now - self._last_toggle_time > 4.0:
            self._last_toggle_time = now
            new_gripper_state = not self._gripper_is_closed
            self._gripper_pub.publish(Bool(data=new_gripper_state))
            state_str = "CLOSE" if new_gripper_state else "OPEN"
            with self._ee_lock:
                ee = self._ee_pose
            self.get_logger().info(
                f'\n{"=" * 60}\n'
                f'[TRACKING TEST] TARGET REACHED & STABLE!\n'
                f'  EE: {ee.pose.position if ee else "Unknown"}\n'
                f'  TOGGLING GRIPPER TO: {state_str}\n'
                f'{"=" * 60}\n'
            )
        self._stable_since = time.monotonic()


def main(args=None):
    rclpy.init(args=args)
    node = TrackingTestNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
