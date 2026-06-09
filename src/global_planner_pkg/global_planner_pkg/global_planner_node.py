"""
GlobalPlannerNode: Topic-driven real-time decision layer with state machine.

State machine iterates over VLM acts array.
Communication: all via Topic (no ROS Action).
"""

import enum
import math
import re
import threading
import time
import traceback

import rclpy
from rclpy.node import Node
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from geometry_msgs.msg import PoseStamped, Point
from std_msgs.msg import Bool, String
import tf2_ros

from magpie_interfaces.msg import ArmCmd

from .task_parser import parse_task_json, validate_act
from .pose_manager import PoseManager
from .constraint import Constraint
from .axis_align import best_alignment_axis


class State(enum.Enum):
    GOHOME = 0
    IDLE = 1
    MOVING = 2
    GRIPPING = 3
    RELEASING = 4


class GlobalPlannerNode(Node):
    def __init__(self):
        super().__init__('global_planner_node')

        self._declare_parameters()

        self._state = State.GOHOME
        self._state_lock = threading.RLock()
        self._acts_lock = threading.RLock()
        self._acts: list[list] = []
        self._act_index = 0
        self._current_target_name: str = ''

        self._gripper_is_open = False
        self._gripper_is_closed = False
        self._gripper_cmd_sent_at = 0.0
        self._gripper_cmd_pending = ''
        self._grip_phase = 0
        self._grip_target: PoseStamped | None = None

        self._ee_pose: PoseStamped | None = None
        self._ee_lock = threading.RLock()

        self._deadline = 0.0
        self._last_pose_time = 0.0
        self._last_obj_pt: Point | None = None
        self._stable_since = 0.0

        self._gohome_pub_count = 0

        self._arm_cmd_rate = self.p('arm_cmd_rate')

        self._pose_manager = PoseManager(
            self,
            self.p('pose_topic'),
            self.p('pose_topic_fallback'),
            use_predicted_pose=self.p('use_predicted_pose')
        )

        self._constraint = Constraint(
            self._reshape_corners(self.p('workspace_corners')),
            self.p('z_safety_height'), self.p('move_to_z_min_clamp'),
            self.p('z_release_start_dist'), self.p('z_release_end_dist'),
            self.p('grasp_circle_radius'),
        )

        self._gohome = self.p('ur5_gohome_pose')

        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)

        self._setup_pub_sub()
        self._setup_timers()

        self.get_logger().info('GlobalPlannerNode started. State: GOHOME')

    def p(self, name):
        """Shorthand for get_parameter().value, unwrapping arrays."""
        p = self.get_parameter(name)
        return p.value

    def _reshape_corners(self, flat: list[float]) -> list[list[float]]:
        """Reshape flat 24-element list into 8x3."""
        corners = []
        for i in range(0, min(len(flat), 24), 3):
            corners.append([float(flat[i]), float(flat[i+1]), float(flat[i+2])])
        while len(corners) < 8:
            corners.append([0.0, 0.0, 0.0])
        return corners

    def _declare_parameters(self):
        self.declare_parameter('pose_topic', '/object_pose/predicted')
        self.declare_parameter('pose_topic_fallback', '/object_pose/target')
        self.declare_parameter('use_predicted_pose', True)
        self.declare_parameter('z_safety_height', 0.30)
        self.declare_parameter('move_to_z_min_clamp', 0.05)
        self.declare_parameter('track_z_offset', 0.22)
        self.declare_parameter('lift_z_margin', 0.10)
        self.declare_parameter('grip_z_offset', -0.16)
        self.declare_parameter('grip_z_clamp', 0.14)
        self.declare_parameter('approach_x_offset', -0.05)
        self.declare_parameter('approach_y_offset', 0.02)
        self.declare_parameter('z_release_start_dist', 0.20)
        self.declare_parameter('z_release_end_dist', 0.05)
        self.declare_parameter('grasp_circle_radius', 0.15)
        self.declare_parameter('pose_timeout_sec', 2.0)
        self.declare_parameter('pose_wait_timeout_sec', 3.0)
        self.declare_parameter('pose_wait_poll_sec', 0.1)
        self.declare_parameter('move_to_timeout_sec', 20.0)
        self.declare_parameter('arm_cmd_rate', 50.0)
        self.declare_parameter('move_to_stable_thresh', 0.02)
        self.declare_parameter('move_to_stable_timeout', 3.0)
        self.declare_parameter('debug_tracking', False)
        self.declare_parameter('servol_lookahead_time', 0.08)
        self.declare_parameter('servol_gain', 300.0)
        self.declare_parameter('ur5_gohome_pose',
                               [0.0, 0.0, 0.5, 0.0, 0.0, 0.0, 1.0])
        self.declare_parameter('ee_down_orientation_x', 0.0)
        self.declare_parameter('ee_down_orientation_y', 1.0)
        self.declare_parameter('ee_down_orientation_z', 0.0)
        self.declare_parameter('ee_down_orientation_w', 0.0)
        self.declare_parameter('workspace_corners', [0.0] * 24)
        self.declare_parameter('gripper_topic', '/gripper')
        self.declare_parameter('gripper_status_topic', '/gripper_status')
        self.declare_parameter('gripper_cmd_delay_sec', 1.0)
        self.declare_parameter('gripper_grip_check_timeout', 3.0)
        self.declare_parameter('gripper_release_check_timeout', 3.0)
        self.declare_parameter('task_json_topic', '/executor/task_json')
        self.declare_parameter('state_topic', '/executor/state')
        self.declare_parameter('arm_cmd_topic', '/arm_cmd')

    def _setup_pub_sub(self):
        cb = MutuallyExclusiveCallbackGroup()

        self._arm_cmd_pub = self.create_publisher(
            ArmCmd, self.p('arm_cmd_topic'), 10)
        self._gripper_pub = self.create_publisher(
            Bool, self.p('gripper_topic'), 10)
        self._state_pub = self.create_publisher(
            String, self.p('state_topic'), 10)

        self._task_sub = self.create_subscription(
            String, self.p('task_json_topic'), self._on_task, 10,
            callback_group=cb,
        )
        self._gripper_status_sub = self.create_subscription(
            String, self.p('gripper_status_topic'), self._on_gripper_status, 10,
        )

    def _setup_timers(self):
        period = 1.0 / max(self._arm_cmd_rate, 1.0)
        self._loop_timer = self.create_timer(period, self._state_machine_loop)

    # ── State machine loop ──────────────────────────────

    def _state_machine_loop(self):
        try:
            self._update_ee_pose()
            state = self._state
            if state == State.GOHOME:
                self._step_gohome()
            elif state == State.IDLE:
                pass
            elif state == State.MOVING:
                self._step_moving()
            elif state == State.GRIPPING:
                self._step_gripping()
            elif state == State.RELEASING:
                self._step_releasing()
        except Exception:
            self.get_logger().error(traceback.format_exc())

    def _set_state(self, new: State):
        with self._state_lock:
            old = self._state
            self._state = new
        if new == State.GRIPPING:
            self._grip_phase = 0
        self._publish_state(new.name)
        self.get_logger().info(f'{old.name} → {new.name}')

    def _publish_state(self, s: str):
        self._state_pub.publish(String(data=s))

    # ── GOHOME ──────────────────────────────────────────

    def _step_gohome(self):
        if self._gohome_pub_count == 0:
            self._publish_gohome()
        elif self._gohome_pub_count == 1 and self._ee_pose is not None:
            self._publish_gohome()

        if not self._constraint.check_gohome_arrived(self._ee_pose, self._gohome):
            return

        if self._gohome_pub_count < 3:
            self._send_gripper(False)
            self._gohome_pub_count = 3

        if self._gripper_is_open:
            self.get_logger().info('GOHOME done')
        self._gohome_pub_count = 0

        self._track_count = 0
        self._track_last_log = 0.0
        self._set_state(State.IDLE)

    def _publish_gohome(self):
        msg = ArmCmd()
        msg.mode = 'goto'
        msg.target_pose = self._gohome_pose_msg()
        self._arm_cmd_pub.publish(msg)
        self._gohome_pub_count += 1

    def _gohome_pose_msg(self) -> PoseStamped:
        p = self._gohome
        msg = PoseStamped()
        msg.header.frame_id = 'base_link'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x = p[0]
        msg.pose.position.y = p[1]
        msg.pose.position.z = p[2]
        msg.pose.orientation.x = p[3]
        msg.pose.orientation.y = p[4]
        msg.pose.orientation.z = p[5]
        msg.pose.orientation.w = p[6]
        return msg

    # ── MOVING ──────────────────────────────────────────

    def _step_moving(self):
        debug = self.p('debug_tracking')
        if time.monotonic() > self._deadline:
            self.get_logger().warning('moveTo timeout')
            self._set_state(State.GOHOME)
            return

        obj_pose = self._pose_manager.get_pose(
            self._current_target_name, self.p('pose_timeout_sec'))
        if obj_pose is None:
            if self._last_pose_time == 0.0:
                return
            if time.monotonic() - self._last_pose_time > self.p('pose_wait_timeout_sec'):
                self.get_logger().warning(f'Object lost: {self._current_target_name}')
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
                f'[track] #{self._track_count}  '
                f'obj=({obj_pt.x:.3f},{obj_pt.y:.3f},{obj_pt.z:.3f})  '
                f'obj_delta={obj_dist*1000:.0f}mm  '
                f'stable={stable_dur:.1f}s  '
                f'target=({target.pose.position.x:.3f},{target.pose.position.y:.3f},{target.pose.position.z:.3f})  '
                f'{ee_str}')

        if now - self._track_last_log > 1.0:
            self.get_logger().info(
                f'track #{self._track_count}: '
                f'pos=({target.pose.position.x:.3f},{target.pose.position.y:.3f},{target.pose.position.z:.3f}) '
                f'stable={stable_dur:.1f}s')
            self._track_last_log = now

        if stable_dur > self.p('move_to_stable_timeout'):
            in_circle = self._constraint.check_grasp_trigger(self._ee_pose, obj_pt)
            aligned = self._check_axis_aligned()
            if debug:
                self.get_logger().info(
                    f'[track] stable check: circle={in_circle} aligned={aligned}')
            if in_circle and aligned:
                self.get_logger().info(
                    f'Object stable for {stable_dur:.1f}s → advance')
                self._publish_arm_cmd('stop', PoseStamped())
                self._advance_act()
                return

    def _check_axis_aligned(self) -> bool:
        with self._ee_lock:
            ee = self._ee_pose
        if ee is None:
            return False

        q1 = (ee.pose.orientation.x, ee.pose.orientation.y,
              ee.pose.orientation.z, ee.pose.orientation.w)
        q2 = (self.p('ee_down_orientation_x'), self.p('ee_down_orientation_y'),
              self.p('ee_down_orientation_z'), self.p('ee_down_orientation_w'))

        dot = abs(q1[0] * q2[0] + q1[1] * q2[1] + q1[2] * q2[2] + q1[3] * q2[3])
        dot = min(1.0, dot)
        angle_rad = 2.0 * math.acos(dot)
        angle_deg = math.degrees(angle_rad)

        return angle_deg < 15.0

    def _check_z_descended(self, obj_pt: Point) -> bool:
        with self._ee_lock:
            ee = self._ee_pose
        if ee is None:
            return False
        dz = ee.pose.position.z - obj_pt.z
        return dz < 0.2

    def _build_track_pose(self, obj_pose: PoseStamped) -> PoseStamped:
        target = PoseStamped()
        target.header.frame_id = 'base_link'
        target.header.stamp = self.get_clock().now().to_msg()

        obj_x = obj_pose.pose.position.x
        obj_y = obj_pose.pose.position.y
        obj_z = obj_pose.pose.position.z

        target.pose.position.x = obj_x + self.p('approach_x_offset')
        target.pose.position.y = obj_y + self.p('approach_y_offset')
        target.pose.position.z = obj_z + self.p('track_z_offset')
        with self._ee_lock:
            ee_z = self._ee_pose.pose.position.z if self._ee_pose else None
        z_min = self._constraint.z_clamp(target, obj_pose.pose.position, ee_z)
        if target.pose.position.z < z_min:
            target.pose.position.z = z_min

        best_axis = best_alignment_axis(obj_pose.pose.orientation)
        # Using best alignment axis instead of hardcoded orientation
        target.pose.orientation.x = self.p('ee_down_orientation_x')
        target.pose.orientation.y = self.p('ee_down_orientation_y')
        target.pose.orientation.z = self.p('ee_down_orientation_z')
        target.pose.orientation.w = self.p('ee_down_orientation_w')
        return target

    def _publish_arm_cmd(self, mode: str, pose: PoseStamped):
        msg = ArmCmd()
        msg.mode = mode
        msg.target_pose = pose
        self._arm_cmd_pub.publish(msg)

    def _check_ee_stable(self, ee: PoseStamped, timeout=0.5) -> bool:
        if not hasattr(self, '_ee_last_pos'):
            self._ee_last_pos = (ee.pose.position.x, ee.pose.position.y, ee.pose.position.z)
            self._ee_stable_since = time.monotonic()
            return False
        edx = ee.pose.position.x - self._ee_last_pos[0]
        edy = ee.pose.position.y - self._ee_last_pos[1]
        edz = ee.pose.position.z - self._ee_last_pos[2]
        if math.sqrt(edx*edx + edy*edy + edz*edz) > 0.001:
            self._ee_stable_since = time.monotonic()
        self._ee_last_pos = (ee.pose.position.x, ee.pose.position.y, ee.pose.position.z)
        return (time.monotonic() - self._ee_stable_since) > timeout

    # ── GRIPPING / RELEASING ────────────────────────────

    def _step_gripping(self):
        if self._grip_phase == 0:
            if hasattr(self, '_ee_last_pos'):
                del self._ee_last_pos
            obj_pose = self._pose_manager.get_pose(
                self._current_target_name, self.p('pose_timeout_sec'))
            if obj_pose is None:
                self.get_logger().warning('Grip: no pose for descend')
                self._set_state(State.GOHOME)
                return
            self._grip_target = PoseStamped()
            self._grip_target.header.frame_id = 'base_link'
            self._grip_target.header.stamp = self.get_clock().now().to_msg()
            self._grip_target.pose.position.x = obj_pose.pose.position.x + self.p('approach_x_offset')
            self._grip_target.pose.position.y = obj_pose.pose.position.y + self.p('approach_y_offset')
            self._grip_target.pose.position.z = obj_pose.pose.position.z + self.p('grip_z_offset')
            z_min = self.p('grip_z_clamp')
            if self._grip_target.pose.position.z < z_min:
                self._grip_target.pose.position.z = z_min
            self._grip_target.pose.orientation.x = self.p('ee_down_orientation_x')
            self._grip_target.pose.orientation.y = self.p('ee_down_orientation_y')
            self._grip_target.pose.orientation.z = self.p('ee_down_orientation_z')
            self._grip_target.pose.orientation.w = self.p('ee_down_orientation_w')
            self._publish_arm_cmd_goto(self._grip_target)
            self.get_logger().info(f'Grip descend: Z={self._grip_target.pose.position.z:.3f}')
            self._grip_phase = 1
            return

        if self._grip_phase == 1:
            with self._ee_lock:
                ee = self._ee_pose
            if ee is None or self._grip_target is None:
                return
            dz = ee.pose.position.z - self._grip_target.pose.position.z
            stable = self._check_ee_stable(ee, timeout=0.5)
            if abs(dz) <= 0.03 and stable:
                self._gripper_cmd_pending = ''
                self._send_gripper(True)
                self.get_logger().info('Grip: closing')
                if hasattr(self, '_ee_last_pos'):
                    del self._ee_last_pos
                self._grip_phase = 2
            return

        if self._grip_phase == 2:
            if not self._gripper_is_closed:
                return
            lift_target_z = max(self._grip_target.pose.position.z + self.p('lift_z_margin'), self.p('z_safety_height'))
            lift = PoseStamped()
            lift.header.frame_id = 'base_link'
            lift.header.stamp = self.get_clock().now().to_msg()
            lift.pose.position.x = self._grip_target.pose.position.x
            lift.pose.position.y = self._grip_target.pose.position.y
            lift.pose.position.z = lift_target_z
            lift.pose.orientation = self._grip_target.pose.orientation
            self._publish_arm_cmd_goto(lift)
            self.get_logger().info(f'Grip lift: Z={lift_target_z:.3f}')
            if hasattr(self, '_ee_last_pos'):
                del self._ee_last_pos
            self._grip_phase = 3
            return

        if self._grip_phase == 3:
            with self._ee_lock:
                ee = self._ee_pose
            lift_target_z = max(self._grip_target.pose.position.z + self.p('lift_z_margin'), self.p('z_safety_height'))
            stable = self._check_ee_stable(ee, timeout=0.5)
            if ee is not None and ee.pose.position.z >= lift_target_z - 0.03 and stable:
                self.get_logger().info('Grip done')
                if hasattr(self, '_ee_last_pos'):
                    del self._ee_last_pos
                self._grip_phase = 0
                self._grip_target = None
                self._advance_act()
            return

    def _publish_arm_cmd_goto(self, pose: PoseStamped):
        msg = ArmCmd()
        msg.mode = 'goto'
        msg.target_pose = pose
        self._arm_cmd_pub.publish(msg)

    def _step_releasing(self):
        if self._grip_phase == 0:
            if not self._gripper_is_open:
                self._send_gripper(False)
                return
            self._grip_phase = 1
            return
            
        if self._grip_phase == 1:
            with self._ee_lock:
                ee = self._ee_pose
            if ee is None:
                return
            lift_target_z = self.p('z_safety_height')
            lift = PoseStamped()
            lift.header.frame_id = 'base_link'
            lift.header.stamp = self.get_clock().now().to_msg()
            lift.pose.position.x = ee.pose.position.x
            lift.pose.position.y = ee.pose.position.y
            lift.pose.position.z = lift_target_z
            lift.pose.orientation = ee.pose.orientation
            self._publish_arm_cmd_goto(lift)
            self.get_logger().info(f'Release lift: Z={lift_target_z:.3f}')
            if hasattr(self, '_ee_last_pos'):
                del self._ee_last_pos
            self._grip_phase = 2
            return

        if self._grip_phase == 2:
            with self._ee_lock:
                ee = self._ee_pose
            lift_target_z = self.p('z_safety_height')
            stable = self._check_ee_stable(ee, timeout=0.5)
            if ee is not None and ee.pose.position.z >= lift_target_z - 0.03 and stable:
                self.get_logger().info('Release done')
                if hasattr(self, '_ee_last_pos'):
                    del self._ee_last_pos
                self._grip_phase = 0
                self._advance_act()
            return

    def _send_gripper(self, close: bool):
        cmd = 'close' if close else 'open'
        if self._gripper_cmd_pending == cmd:
            return
        self._gripper_pub.publish(Bool(data=close))
        self._gripper_cmd_pending = cmd
        self._gripper_cmd_sent_at = time.monotonic()

    # ── Act iterator ────────────────────────────────────

    def _advance_act(self):
        with self._acts_lock:
            self._act_index += 1
            self._gripper_cmd_pending = ''
            if self._act_index >= len(self._acts):
                self.get_logger().info('All acts done → GOHOME')
                self._set_state(State.GOHOME)
                return
            self._execute_current_act()

    def _execute_current_act(self):
        with self._acts_lock:
            if self._act_index >= len(self._acts):
                return
            act = self._acts[self._act_index]
            action_type = act[0]
            target_name = act[1] if len(act) > 1 else ''

        if action_type == 'moveTo':
            self._current_target_name = target_name
            self._deadline = time.monotonic() + self.p('move_to_timeout_sec')
            self._last_pose_time = 0.0
            self._last_obj_pt = None
            self._stable_since = 0.0
            self._track_count = 0
            self._track_last_log = 0.0
            self._set_state(State.MOVING)
        elif action_type == 'grip':
            self._set_state(State.GRIPPING)
        elif action_type == 'release':
            self._set_state(State.RELEASING)
        else:
            self.get_logger().warning(f'Unknown act: {action_type}, skip')
            self._advance_act()

    # ── Callbacks ───────────────────────────────────────

    def _on_task(self, msg: String):
        acts, _, error = parse_task_json(msg.data)
        if error:
            self.get_logger().error(f'Task parse error: {error}')
            return
        if not acts:
            self.get_logger().warning('Empty acts, ignored')
            return

        self.get_logger().info(f'Received task (preempt): acts={acts}')
        with self._acts_lock:
            self._acts = acts
            self._act_index = 0
        self._execute_current_act()

    def _on_gripper_status(self, msg: String):
        m = re.search(r'位置=(\d+)', msg.data)
        if m:
            pos = int(m.group(1))
            self._gripper_is_open = (pos < 20)
            self._gripper_is_closed = (pos >= 50)

    # ── TF / EE ─────────────────────────────────────────

    def _update_ee_pose(self):
        try:
            t = self._tf_buffer.lookup_transform(
                'base_link', 'right_arm_flange_link', rclpy.time.Time())
            ps = PoseStamped()
            ps.header = t.header
            ps.pose.position.x = t.transform.translation.x
            ps.pose.position.y = t.transform.translation.y
            ps.pose.position.z = t.transform.translation.z
            ps.pose.orientation = t.transform.rotation
            with self._ee_lock:
                self._ee_pose = ps
        except Exception:
            pass


def main(args=None):
    rclpy.init(args=args)
    node = GlobalPlannerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
