#!/usr/bin/env python3
"""
TrackingTestNode: Subclasses GlobalPlannerNode to run a continuous tracking test.
Once an object is tracked, stable and aligned, it toggles the gripper state and keeps tracking.
"""

import math
import time
import rclpy
from geometry_msgs.msg import PoseStamped, Point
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
        debug = self.p('debug_tracking')
        if time.monotonic() > self._deadline:
            self.get_logger().warning('[TEST MODE] moveTo timeout (object moving), extending deadline')
            self._deadline = time.monotonic() + self.p('move_to_timeout_sec')

        obj_pose = self._pose_manager.get_pose(
            self._current_target_name, self.p('pose_timeout_sec'))
        if obj_pose is None:
            if self._last_pose_time == 0.0:
                return
            if time.monotonic() - self._last_pose_time > self.p('pose_wait_timeout_sec'):
                self.get_logger().warning(f'[TEST MODE] Object lost: {self._current_target_name}')
                self._set_state(State.GOHOME)
            return

        self._last_pose_time = time.monotonic()

        obj_pt = Point()
        obj_pt.x = obj_pose.pose.position.x
        obj_pt.y = obj_pose.pose.position.y
        obj_pt.z = obj_pose.pose.position.z

        obj_dist = 0.0
        if self._last_obj_pt is not None:
            dx = obj_pt.x - self._last_obj_pt.x
            dy = obj_pt.y - self._last_obj_pt.y
            dz = obj_pt.z - self._last_obj_pt.z
            obj_dist = math.sqrt(dx * dx + dy * dy + dz * dz)
            if obj_dist > self.p('move_to_stable_thresh'):
                self._stable_since = time.monotonic()
                # Extend the deadline if the object is still moving
                self._deadline = max(self._deadline, time.monotonic() + self.p('move_to_timeout_sec'))

        self._last_obj_pt = obj_pt
        if self._stable_since == 0.0:
            self._stable_since = time.monotonic()

        target = self._build_track_pose(obj_pose)
        self._publish_arm_cmd('track', target)

        self._track_count += 1
        now = time.monotonic()
        stable_dur = now - self._stable_since

        if debug and self._track_count % 10 == 0:
            with self._ee_lock:
                ee = self._ee_pose
            ee_str = ''
            if ee:
                ee_str = f'ee=({ee.pose.position.x:.3f},{ee.pose.position.y:.3f},{ee.pose.position.z:.3f})'
            self.get_logger().info(
                f'[TEST-track] #{self._track_count}  '
                f'obj=({obj_pt.x:.3f},{obj_pt.y:.3f},{obj_pt.z:.3f})  '
                f'obj_delta={obj_dist*1000:.0f}mm  '
                f'stable={stable_dur:.1f}s  '
                f'target=({target.pose.position.x:.3f},{target.pose.position.y:.3f},{target.pose.position.z:.3f})  '
                f'{ee_str}')

        if now - self._track_last_log > 1.0:
            self.get_logger().info(
                f'[TEST-track] #{self._track_count}: '
                f'pos=({target.pose.position.x:.3f},{target.pose.position.y:.3f},{target.pose.position.z:.3f}) '
                f'stable={stable_dur:.1f}s')
            self._track_last_log = now

        if stable_dur > self.p('move_to_stable_timeout'):
            in_circle = self._constraint.check_grasp_trigger(self._ee_pose, obj_pt)
            aligned = self._check_axis_aligned()
            if debug:
                self.get_logger().info(
                    f'[TEST-track] stable check: circle={in_circle} aligned={aligned}')
            if in_circle and aligned:
                if now - self._last_toggle_time > 4.0:
                    self._last_toggle_time = now
                    # Toggle gripper state based on current gripper status
                    new_gripper_state = not self._gripper_is_closed
                    self._gripper_pub.publish(Bool(data=new_gripper_state))
                    state_str = "CLOSE" if new_gripper_state else "OPEN"
                    self.get_logger().info(
                        f'\n' + '=' * 60 + '\n'
                        f'[TRACKING TEST] TARGET REACHED & STABLE!\n'
                        f'  EE: {self._ee_pose.pose.position if self._ee_pose else "Unknown"}\n'
                        f'  OBJ: {obj_pt.x:.3f}, {obj_pt.y:.3f}, {obj_pt.z:.3f}\n'
                        f'  TOGGLING GRIPPER TO: {state_str}\n'
                        + '=' * 60 + '\n'
                    )
                    # Reset stable_since to prevent instant double toggle
                    self._stable_since = now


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
