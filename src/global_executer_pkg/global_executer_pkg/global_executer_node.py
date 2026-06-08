"""
GlobalExecutorNode: Topic-driven real-time decision layer with state machine.

State machine iterates over VLM acts array.
Communication: all via Topic (no ROS Action).
"""

import enum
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


class GlobalExecutorNode(Node):
    def __init__(self):
        super().__init__('global_executer_node')

        self._declare_parameters()

        self._state = State.GOHOME
        self._state_lock = threading.Lock()
        self._acts: list[list] = []
        self._act_index = 0
        self._current_target_name: str = ''

        self._gripper_is_open = False
        self._gripper_is_closed = False
        self._gripper_cmd_sent_at = 0.0

        self._ee_pose: PoseStamped | None = None
        self._ee_lock = threading.Lock()

        self._deadline = 0.0
        self._last_pose_time = 0.0

        self._gohome_pub_count = 0

        self._arm_cmd_rate = self.p('arm_cmd_rate')

        self._pose_manager = PoseManager(
            self, self.p('pose_topic'), self.p('pose_topic_fallback'))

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

        self.get_logger().info('GlobalExecutorNode started. State: GOHOME')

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
        self.declare_parameter('move_to_z_min_clamp', 0.30)
        self.declare_parameter('track_z_offset', 0.22)
        self.declare_parameter('z_release_start_dist', 0.20)
        self.declare_parameter('z_release_end_dist', 0.05)
        self.declare_parameter('grasp_circle_radius', 0.15)
        self.declare_parameter('pose_timeout_sec', 2.0)
        self.declare_parameter('pose_wait_timeout_sec', 3.0)
        self.declare_parameter('pose_wait_poll_sec', 0.1)
        self.declare_parameter('move_to_tracking_timeout_sec', 20.0)
        self.declare_parameter('move_to_timeout_sec', 20.0)
        self.declare_parameter('arm_cmd_rate', 50.0)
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
        if time.monotonic() > self._deadline:
            self.get_logger().warn('moveTo timeout')
            self._set_state(State.GOHOME)
            return

        obj_pose = self._pose_manager.get_pose(
            self._current_target_name, self.p('pose_timeout_sec'))
        if obj_pose is None:
            if self._last_pose_time == 0.0:
                return
            if time.monotonic() - self._last_pose_time > self.p('pose_wait_timeout_sec'):
                self.get_logger().warn(f'Object lost: {self._current_target_name}')
                self._set_state(State.GOHOME)
            return

        self._last_pose_time = time.monotonic()

        target = self._build_track_pose(obj_pose)
        self._publish_arm_cmd('track', target)

        self._track_count += 1
        now = time.monotonic()
        if now - self._track_last_log > 1.0:
            self.get_logger().info(
                f'track #{self._track_count}: '
                f'pos=({target.pose.position.x:.3f},{target.pose.position.y:.3f},{target.pose.position.z:.3f})')
            self._track_last_log = now

        obj_pt = Point()
        obj_pt.x = obj_pose.pose.position.x
        obj_pt.y = obj_pose.pose.position.y
        obj_pt.z = obj_pose.pose.position.z
        if self._constraint.check_grasp_trigger(self._ee_pose, obj_pt):
            self.get_logger().info('Constraint circle triggered')
            self._set_state(State.GRIPPING)

    def _build_track_pose(self, obj_pose: PoseStamped) -> PoseStamped:
        target = PoseStamped()
        target.header.frame_id = 'base_link'
        target.header.stamp = self.get_clock().now().to_msg()

        target.pose.position.x = obj_pose.pose.position.x
        target.pose.position.y = obj_pose.pose.position.y
        target.pose.position.z = obj_pose.pose.position.z + self.p('track_z_offset')
        z_min = self.p('move_to_z_min_clamp')
        if target.pose.position.z < z_min:
            target.pose.position.z = z_min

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

    # ── GRIPPING / RELEASING ────────────────────────────

    def _step_gripping(self):
        if not self._gripper_is_closed:
            self._send_gripper(True)
            return
        self._advance_act()

    def _step_releasing(self):
        if not self._gripper_is_open:
            self._send_gripper(False)
            return
        self._advance_act()

    def _send_gripper(self, close: bool):
        self._gripper_pub.publish(Bool(data=close))
        self._gripper_cmd_sent_at = time.monotonic()

    # ── Act iterator ────────────────────────────────────

    def _advance_act(self):
        self._act_index += 1
        if self._act_index >= len(self._acts):
            self.get_logger().info('All acts done → GOHOME')
            self._set_state(State.GOHOME)
            return
        self._execute_current_act()

    def _execute_current_act(self):
        act = self._acts[self._act_index]
        action_type = act[0]

        if action_type == 'moveTo':
            self._current_target_name = act[1] if len(act) > 1 else ''
            self._deadline = time.monotonic() + self.p('move_to_timeout_sec')
            self._last_pose_time = 0.0
            self._set_state(State.MOVING)
        elif action_type == 'grip':
            self._set_state(State.GRIPPING)
        elif action_type == 'release':
            self._set_state(State.RELEASING)
        else:
            self.get_logger().warn(f'Unknown act: {action_type}, skip')
            self._advance_act()

    # ── Callbacks ───────────────────────────────────────

    def _on_task(self, msg: String):
        acts, _, error = parse_task_json(msg.data)
        if error:
            self.get_logger().error(f'Task parse error: {error}')
            return
        if not acts:
            self.get_logger().warn('Empty acts, ignored')
            return

        self.get_logger().info(f'Received task (preempt): acts={acts}')
        self._acts = acts
        self._act_index = 0
        self._execute_current_act()

    def _on_gripper_status(self, msg: String):
        m = re.search(r'位置=(\d+)', msg.data)
        if m:
            pos = int(m.group(1))
            self._gripper_is_open = (pos == 0)
            self._gripper_is_closed = (pos >= 200)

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
    node = GlobalExecutorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
