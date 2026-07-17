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

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from geometry_msgs.msg import PoseStamped, Point
from std_msgs.msg import Bool, String
from visualization_msgs.msg import Marker, MarkerArray
import tf2_ros

from geometry_msgs.msg import Quaternion

from magpie_interfaces.msg import ArmCmd
from magpie_interfaces.srv import StopTracking

from .task_parser import parse_task_json
from .pose_manager import PoseManager
from .constraint import Constraint
from .axis_align import (compute_approach_dir,
                          check_grasp_feasibility, build_grip_pose,
                          quaternion_to_axes, ray_bbox_intersection,
                          is_on_table, _quat_multiply,
                          grasp_from_bbox_projection)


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
        self._pending_acts: list[list] | None = None
        self._act_index = 0
        self._current_target_name: str = ''

        self._approach_dir: np.ndarray = np.array([0.0, 0.0, -1.0], dtype=np.float64)
        self._grasp_line_dir: np.ndarray = np.array([1.0, 0.0, 0.0], dtype=np.float64)

        self._gripper_is_open = False
        self._gripper_is_closed = False
        self._gripper_cmd_sent_at = 0.0
        self._gripper_cmd_pending = ''
        self._grip_phase = 0
        self._grip_target: PoseStamped | None = None
        self._grip_lift_target: PoseStamped | None = None

        self._ee_pose: PoseStamped | None = None
        self._ee_lock = threading.RLock()

        self._deadline = 0.0
        self._last_pose_time = 0.0
        self._last_obj_pt: Point | None = None
        self._stable_since = 0.0
        self._stable_start_obj_pt: Point | None = None  # 稳定窗口起始的物体位置
        self._out_of_workspace_since = 0.0
        self._lock_xy_since = 0.0
        self._moving_start_time = 0.0
        self._last_warmup_log_time = 0.0
        self._warmup_done = False

        self._actual_descent = 0.0
        self._grip_start_d_surface = 0.0
        self._grip_min_d_surface = float('inf')
        self._grip_min_d_surface_since = 0.0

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
        self.declare_parameter('hover_height', 0.28)
        self.declare_parameter('target_offset_x', 0.0)
        self.declare_parameter('target_offset_y', 0.0)
        self.declare_parameter('target_offset_z', 0.0)
        self.declare_parameter('grip_depth', 0.0)
        self.declare_parameter('gripper_width', 0.14)
        self.declare_parameter('kalman_warmup_frames', 10)
        self.declare_parameter('gripper_axis', 0)
        self.declare_parameter('approach_axis_idx', 2)
        self.declare_parameter('grip_target_overshoot', 0.5)
        self.declare_parameter('max_approach_tilt_deg', 45.0)
        self.declare_parameter('table_z', 0.0)
        self.declare_parameter('table_lift_margin', 0.10)
        self.declare_parameter('ee_is_close_dist_tol', 0.06)
        self.declare_parameter('lock_xy_tol', 0.03)
        self.declare_parameter('lock_hold_time', 1.5)
        self.declare_parameter('ee_obj_grip_dist_tol', [0.165, 0.24])
        self.declare_parameter('grip_stall_timeout', 0.5)
        self.declare_parameter('use_dynamic_orientation', True)
        self.declare_parameter('pose_timeout_sec', 3.0)
        self.declare_parameter('pose_wait_timeout_sec', 5.0)
        self.declare_parameter('move_to_timeout_sec', 20.0)
        self.declare_parameter('arm_cmd_rate', 50.0)
        self.declare_parameter('move_to_stable_thresh', 0.02)
        self.declare_parameter('move_to_stable_timeout', 3.0)
        self.declare_parameter('debug_tracking', False)
        self.declare_parameter('debug_timing', False)
        self.declare_parameter('debug_target_pose', False)
        self.declare_parameter('debug_target_pose_topic', '/global_planner/target_pose_marker')
        self.declare_parameter('ur5_gohome_pose',
                               [0.0, 0.0, 0.5, 0.0, 0.0, 0.0, 1.0])
        self.declare_parameter('workspace_corners', [0.0] * 24)
        self.declare_parameter('gripper_topic', '/gripper')
        self.declare_parameter('gripper_status_topic', '/gripper_status')
        self.declare_parameter('gripper_grip_check_timeout', 3.0)
        self.declare_parameter('gripper_release_check_timeout', 3.0)
        self.declare_parameter('task_json_topic', '/executor/task_json')
        self.declare_parameter('state_topic', '/executor/state')
        self.declare_parameter('arm_cmd_topic', '/arm_cmd')

    def _build_track_pose(self, obj_pose: PoseStamped) -> PoseStamped | None:
        target = PoseStamped()
        target.header.frame_id = obj_pose.header.frame_id
        target.header.stamp = obj_pose.header.stamp

        result = self._get_obj_in_base_link()
        if result is None:
            return None
        obj_pos, orientation, dims = result

        self.get_logger().info(
            f'[build_track] obj=({obj_pos[0]:.4f},{obj_pos[1]:.4f},{obj_pos[2]:.4f}) dims={dims}')

        with self._ee_lock:
            ee = self._ee_pose
        if ee is None:
            tcp_pos = obj_pos + np.array([0.0, 0.0, 0.3], dtype=np.float64)
            current_ee_quat = None
        else:
            tcp_pos = np.array([ee.pose.position.x,
                                ee.pose.position.y,
                                ee.pose.position.z], dtype=np.float64)
            current_ee_quat = ee.pose.orientation

        if dims is None or len(dims) < 3:
            approach_dir = np.array([0.0, 0.0, -1.0], dtype=np.float64)
            grasp_line_dir = np.array([1.0, 0.0, 0.0], dtype=np.float64)
            contact_point = obj_pos
        else:
            if is_on_table(obj_pos, dims, self.p('table_z')):
                approach_dir = np.array([0.0, 0.0, -1.0], dtype=np.float64)
                grasp_line_dir, _ = grasp_from_bbox_projection(
                    orientation, dims, approach_dir)
            else:
                approach_dir, _ = compute_approach_dir(
                    orientation, obj_pos, tcp_pos,
                    self.p('max_approach_tilt_deg'))
                _, grasp_line_dir, _ = check_grasp_feasibility(
                    orientation, dims, approach_dir, self.p('gripper_width'))

            hit = ray_bbox_intersection(tcp_pos, obj_pos, orientation, dims)
            if hit is not None:
                _, contact_point = hit
            else:
                contact_point = obj_pos

        self._approach_dir = approach_dir
        self._grasp_line_dir = grasp_line_dir

        hover_height = self.p('hover_height')
        target_pos = contact_point + (-approach_dir) * hover_height

        # 手动微调偏移量 (base_link 坐标系)
        target_pos[0] += self.p('target_offset_x')
        target_pos[1] += self.p('target_offset_y')
        target_pos[2] += self.p('target_offset_z')

        self.get_logger().info(
            f'[build_track] approach=({approach_dir[0]:.2f},{approach_dir[1]:.2f},{approach_dir[2]:.2f}) '
            f'grasp=({grasp_line_dir[0]:.2f},{grasp_line_dir[1]:.2f},{grasp_line_dir[2]:.2f}) '
            f'contact=({contact_point[0]:.3f},{contact_point[1]:.3f},{contact_point[2]:.3f}) '
            f'target=({target_pos[0]:.3f},{target_pos[1]:.3f},{target_pos[2]:.3f})')

        gripper_axis = self.p('gripper_axis')
        approach_axis_idx = self.p('approach_axis_idx')
        if approach_axis_idx == gripper_axis:
            self.get_logger().error(
                f'approach_axis_idx({approach_axis_idx}) must differ from gripper_axis({gripper_axis}), skip')
            self._advance_act()
            return None

        grip_pos, grip_quat = build_grip_pose(
            approach_dir, grasp_line_dir, target_pos, 0.0,
            approach_axis_idx, gripper_axis, current_ee_quat)

        target.pose.position.x = grip_pos[0]
        target.pose.position.y = grip_pos[1]
        target.pose.position.z = grip_pos[2]
        target.pose.orientation.x = grip_quat[0]
        target.pose.orientation.y = grip_quat[1]
        target.pose.orientation.z = grip_quat[2]
        target.pose.orientation.w = grip_quat[3]

        if self._target_pose_marker_pub is not None:
            self._publish_target_pose_marker(target)

        return target

    def _publish_target_pose_marker(self, target_pose: PoseStamped):
        stamp = self.get_clock().now().to_msg()
        marker_arr = MarkerArray()

        cube = Marker()
        cube.header.frame_id = 'base_link'
        cube.header.stamp = stamp
        cube.ns = "target_pose"
        cube.id = 0
        cube.type = Marker.CUBE
        cube.action = Marker.ADD
        cube.pose = target_pose.pose
        cube.scale.x = 0.03
        cube.scale.y = 0.03
        cube.scale.z = 0.03
        cube.color.r = 1.0
        cube.color.g = 0.5
        cube.color.b = 0.0
        cube.color.a = 0.8
        cube.lifetime.sec = 0
        cube.lifetime.nanosec = 500000000
        marker_arr.markers.append(cube)

        ee_q = np.array([target_pose.pose.orientation.x,
                         target_pose.pose.orientation.y,
                         target_pose.pose.orientation.z,
                         target_pose.pose.orientation.w],
                        dtype=np.float64)
        q_rot_map = [
            np.array([0.0, 0.0, 0.0, 1.0], dtype=np.float64),
            np.array([0.0, 0.0, 0.70710678, 0.70710678], dtype=np.float64),
            np.array([0.0, -0.70710678, 0.0, 0.70710678], dtype=np.float64),
        ]
        color_map = [(1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)]

        for axis_idx in range(3):
            arrow = Marker()
            arrow.header.frame_id = 'base_link'
            arrow.header.stamp = stamp
            arrow.ns = "target_pose"
            arrow.id = axis_idx + 1
            arrow.type = Marker.ARROW
            arrow.action = Marker.ADD
            arrow.pose.position = target_pose.pose.position
            q_arrow = _quat_multiply(ee_q, q_rot_map[axis_idx])
            arrow.pose.orientation.x = float(q_arrow[0])
            arrow.pose.orientation.y = float(q_arrow[1])
            arrow.pose.orientation.z = float(q_arrow[2])
            arrow.pose.orientation.w = float(q_arrow[3])
            arrow.scale.x = 0.15
            arrow.scale.y = 0.01
            arrow.scale.z = 0.02
            r, g, b = color_map[axis_idx]
            arrow.color.r = r
            arrow.color.g = g
            arrow.color.b = b
            arrow.color.a = 0.9
            arrow.lifetime.sec = 0
            arrow.lifetime.nanosec = 500000000
            marker_arr.markers.append(arrow)

        self._target_pose_marker_pub.publish(marker_arr)

    def _setup_pub_sub(self):
        cb = MutuallyExclusiveCallbackGroup()

        self._arm_cmd_pub = self.create_publisher(
            ArmCmd, self.p('arm_cmd_topic'), 10)
        self._gripper_pub = self.create_publisher(
            Bool, self.p('gripper_topic'), 10)
        self._state_pub = self.create_publisher(
            String, self.p('state_topic'), 10)
        if self.p('debug_target_pose'):
            self._target_pose_marker_pub = self.create_publisher(
                MarkerArray, self.p('debug_target_pose_topic'), 10)
        else:
            self._target_pose_marker_pub = None

        self._tracking_stop_client = self.create_client(
            StopTracking, '/tracking/stop')
        self._kalman_stop_client = self.create_client(
            StopTracking, '/kalman/stop')
        self._object_pose_stop_client = self.create_client(
            StopTracking, '/object_pose/stop')
        self._fp_stop_client = self.create_client(
            StopTracking, '/foundation_pose/stop')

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
        # 消费位姿通知队列: 确保 MOVING 状态立即感知到新数据
        while self._pose_manager.pop_notify() is not None:
            pass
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

    def _set_state(self, new: State, stop_tracking=True):
        with self._state_lock:
            old = self._state
            self._state = new
        if new == State.GOHOME and stop_tracking:
            self._stop_tracking()
        if new == State.GRIPPING:
            self._grip_phase = 0
        self._publish_state(new.name)
        self.get_logger().info(f'{old.name} → {new.name}')

    def _publish_state(self, s: str):
        self._state_pub.publish(String(data=s))

    def _stop_tracking(self):
        # 清空本地位姿缓存，防止话题残留和历史位姿误触发新任务
        self._pose_manager.clear()

        if not self._tracking_stop_client.service_is_ready():
            self.get_logger().debug('Tracking stop service not available, skip')
        else:
            req = StopTracking.Request()
            req.session_id = ''
            future = self._tracking_stop_client.call_async(req)
            future.add_done_callback(self._on_tracking_stopped)
            
        if not self._kalman_stop_client.service_is_ready():
            self.get_logger().debug('Kalman stop service not available, skip')
        else:
            req_k = StopTracking.Request()
            req_k.session_id = ''
            future_k = self._kalman_stop_client.call_async(req_k)
            future_k.add_done_callback(self._on_kalman_stopped)

        if not self._object_pose_stop_client.service_is_ready():
            self.get_logger().debug('Object Pose stop service not available, skip')
        else:
            req_o = StopTracking.Request()
            req_o.session_id = ''
            future_o = self._object_pose_stop_client.call_async(req_o)
            future_o.add_done_callback(self._on_object_pose_stopped)

        if self._fp_stop_client.service_is_ready():
            req_f = StopTracking.Request()
            req_f.session_id = ''
            future_f = self._fp_stop_client.call_async(req_f)
        else:
            self.get_logger().debug('FP stop service not available, skip')

    def _on_tracking_stopped(self, future):
        try:
            resp = future.result()
            if resp.success:
                self.get_logger().info(f'Tracking stopped: {resp.message}')
            else:
                self.get_logger().warning(f'Tracking stop failed: {resp.message}')
        except Exception as e:
            self.get_logger().warning(f'Tracking stop error: {e}')

    def _on_kalman_stopped(self, future):
        try:
            resp = future.result()
            if resp.success:
                self.get_logger().info(f'Kalman stopped: {resp.message}')
            else:
                self.get_logger().warning(f'Kalman stop failed: {resp.message}')
        except Exception as e:
            self.get_logger().warning(f'Kalman stop error: {e}')

    def _on_object_pose_stopped(self, future):
        try:
            resp = future.result()
            if resp.success:
                self.get_logger().info(f'Object Pose history cleared: {resp.message}')
            else:
                self.get_logger().warning(f'Object Pose clear failed: {resp.message}')
        except Exception as e:
            self.get_logger().warning(f'Object Pose clear error: {e}')

    # ── GOHOME ──────────────────────────────────────────

    def _step_gohome(self):
        if self._gohome_pub_count == 0:
            self._publish_gohome()
        elif self._gohome_pub_count == 1 and self._ee_pose is not None:
            self._publish_gohome()

        if not self._constraint.check_gohome_arrived(self._ee_pose, self._gohome):
            return

        last_was_grip = False
        with self._acts_lock:
            if self._acts:
                last_act = self._acts[-1]
                if last_act[0] == 'grip':
                    last_was_grip = True

        if self._gohome_pub_count < 3:
            if last_was_grip:
                self.get_logger().info('Last act was grip, keeping gripper closed at GOHOME')
                self._send_gripper(True)
            else:
                self._send_gripper(False)
            self._gohome_pub_count = 3

        if not last_was_grip:
            if not self._gripper_is_open:
                if time.monotonic() - self._gripper_cmd_sent_at > self.p('gripper_release_check_timeout'):
                    self.get_logger().warning('GOHOME: Gripper release timeout. Proceeding anyway.')
                else:
                    return

        self.get_logger().info('GOHOME done')
        self._gohome_pub_count = 0

        self._track_count = 0
        self._track_last_log = 0.0

        # Check if there is a preemptive pending task from VLM
        with self._acts_lock:
            pending = self._pending_acts
            self._pending_acts = None

        if pending is not None:
            self.get_logger().info(f'Transitioning from GOHOME to execute preempted task: {pending}')
            with self._acts_lock:
                self._acts = pending
                self._act_index = 0
            self._execute_current_act()
        else:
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
        debug_timing = self.p('debug_timing')

        # ── Kalman warmup: wait for 1.5 seconds for Kalman filter to stabilize with FP/Cutie ──
        if not self._warmup_done:
            elapsed_moving = time.monotonic() - self._moving_start_time
            warmup_time = 1.5
            if elapsed_moving < warmup_time:
                obj_pose = self._pose_manager.get_pose(
                    self._current_target_name, self.p('pose_timeout_sec'))
                if obj_pose is not None:
                    self._last_pose_time = time.monotonic()
                
                now = time.monotonic()
                if now - self._last_warmup_log_time > 1.0:
                    self.get_logger().info(f'Kalman warmup: waiting for FP/Cutie to stabilize... ({elapsed_moving:.1f}s/{warmup_time}s)')
                    self._last_warmup_log_time = now
                return
            self._warmup_done = True
            self.get_logger().info('Kalman warmup complete, starting moveTo')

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

        t_recv = time.monotonic()
        ros_now = self.get_clock().now()
        pose_age_ms = (ros_now.nanoseconds * 1e-9
                       - (obj_pose.header.stamp.sec
                          + obj_pose.header.stamp.nanosec * 1e-9)) * 1000.0

        self._last_pose_time = t_recv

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
                self._stable_start_obj_pt = None
                self._deadline = max(self._deadline, time.monotonic() + self.p('move_to_timeout_sec'))

        self._last_obj_pt = obj_pt
        if self._stable_since == 0.0:
            self._stable_since = time.monotonic()

        target = self._build_track_pose(obj_pose)
        if target is None:
            return

        axis = self._approach_dir
        with self._ee_lock:
            ee = self._ee_pose
        perp_dist = 0.0
        if ee is not None:
            v = [ee.pose.position.x - target.pose.position.x,
                 ee.pose.position.y - target.pose.position.y,
                 ee.pose.position.z - target.pose.position.z]
            v_para = [axis[0] * (v[0]*axis[0] + v[1]*axis[1] + v[2]*axis[2]),
                      axis[1] * (v[0]*axis[0] + v[1]*axis[1] + v[2]*axis[2]),
                      axis[2] * (v[0]*axis[0] + v[1]*axis[1] + v[2]*axis[2])]
            v_perp = [v[0] - v_para[0], v[1] - v_para[1], v[2] - v_para[2]]
            perp_dist = math.sqrt(v_perp[0]**2 + v_perp[1]**2 + v_perp[2]**2)
        close_enough = perp_dist <= self.p('ee_is_close_dist_tol')

        # 垂轴距离超出容限则重置稳定计时
        if not close_enough:
            self._stable_since = time.monotonic()
            self._stable_start_obj_pt = None
        else:
            # 累积位移检查: 防止 Kalman 平滑输出导致帧间差 < 2cm 但物体实际在缓慢移动
            if self._stable_start_obj_pt is None:
                self._stable_start_obj_pt = obj_pt
            else:
                accum_dx = obj_pt.x - self._stable_start_obj_pt.x
                accum_dy = obj_pt.y - self._stable_start_obj_pt.y
                accum_dz = obj_pt.z - self._stable_start_obj_pt.z
                accum_dist = math.sqrt(accum_dx*accum_dx + accum_dy*accum_dy + accum_dz*accum_dz)
                if accum_dist > 0.03:   # 3cm 累积位移 → 物体还在动, 重置计时
                    self._stable_since = time.monotonic()
                    self._stable_start_obj_pt = obj_pt

        # ── xy 圆形锁定判定: goal 中心与 TCP 的 xy 欧式距离 ──
        goal_xy_dist = 0.0
        if ee is not None:
            dx_xy = ee.pose.position.x - target.pose.position.x
            dy_xy = ee.pose.position.y - target.pose.position.y
            goal_xy_dist = math.sqrt(dx_xy * dx_xy + dy_xy * dy_xy)
            if goal_xy_dist > self.p('lock_xy_tol'):
                self._lock_xy_since = time.monotonic()
        if self._lock_xy_since == 0.0:
            self._lock_xy_since = time.monotonic()

        # Check if the target is out of the workspace (cyan bounding box)
        if not self._constraint.check_workspace(target):
            if self._out_of_workspace_since == 0.0:
                self._out_of_workspace_since = time.monotonic()
            else:
                elapsed_out = time.monotonic() - self._out_of_workspace_since
                if elapsed_out > 3.0:
                    self.get_logger().warning(
                        f'Target {self._current_target_name} is OUTSIDE the workspace limit. '
                        f'Tracking for {elapsed_out:.1f}s (>3.0s). Aborting task and returning home to wait for new VLM commands.'
                    )
                    with self._acts_lock:
                        self._acts = []
                        self._act_index = 0
                        self._pending_acts = None
                    self._set_state(State.GOHOME)
                    return
        else:
            self._out_of_workspace_since = 0.0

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
            timing_str = ''
            if debug_timing:
                timing_str = f'  pose_age={pose_age_ms:.0f}ms'
            self.get_logger().info(
                f'[track] #{self._track_count}  '
                f'obj=({obj_pt.x:.3f},{obj_pt.y:.3f},{obj_pt.z:.3f})  '
                f'obj_delta={obj_dist*1000:.0f}mm  '
                f'stable={stable_dur:.1f}s  '
                f'perp={perp_dist:.3f}  '
                f'target=({target.pose.position.x:.3f},{target.pose.position.y:.3f},{target.pose.position.z:.3f})  '
                f'{ee_str}{timing_str}')

        if now - self._track_last_log > 1.0:
            timing_str = f' pose_age={pose_age_ms:.0f}ms' if debug_timing else ''
            self.get_logger().info(
                f'track #{self._track_count}: '
                f'pos=({target.pose.position.x:.3f},{target.pose.position.y:.3f},{target.pose.position.z:.3f}) '
                f'stable={stable_dur:.1f}s{timing_str}')
            self._track_last_log = now

        if stable_dur > self.p('move_to_stable_timeout'):
            lock_xy_held = now - self._lock_xy_since
            if debug:
                self.get_logger().info(
                    f'[track] stable check: perp_dist={perp_dist:.3f} tol={self.p("ee_is_close_dist_tol"):.3f} '
                    f'goal_xy_dist={goal_xy_dist:.3f} tol={self.p("lock_xy_tol"):.3f} '
                    f'lock_xy_held={lock_xy_held:.1f}s need={self.p("lock_hold_time"):.1f}s')
            if close_enough and lock_xy_held > self.p('lock_hold_time'):
                self.get_logger().info(
                    f'Object stable for {stable_dur:.1f}s, xy locked for {lock_xy_held:.1f}s → advance')
                self._publish_arm_cmd('stop', PoseStamped())
                self._advance_act()
                return

    def _publish_arm_cmd(self, mode: str, pose: PoseStamped):
        if mode != 'stop':
            # 传入当前的真实末端位姿，算出射线交点
            with self._ee_lock:
                current_ee = self._ee_pose
            pose = self._constraint.clamp_to_workspace(pose, current_ee)
            
        msg = ArmCmd()
        msg.mode = mode
        msg.target_pose = pose
        self._arm_cmd_pub.publish(msg)

    def _publish_arm_cmd_goto(self, pose: PoseStamped):
        with self._ee_lock:
            current_ee = self._ee_pose
        pose = self._constraint.clamp_to_workspace(pose, current_ee)
        
        msg = ArmCmd()
        msg.mode = 'goto'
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
        grip_tol = self.p('ee_obj_grip_dist_tol')
        approach_dir = getattr(self, '_approach_dir',
                               np.array([0.0, 0.0, -1.0], dtype=np.float64))

        if self._grip_phase == 0:
            if hasattr(self, '_ee_last_pos'):
                del self._ee_last_pos
            result = self._get_obj_in_base_link()
            if result is None:
                self.get_logger().warning('Grip: no pose for descend')
                self._set_state(State.GOHOME)
                return
            obj_pos, orientation, dims = result

            if dims is not None and len(dims) >= 3:
                if is_on_table(obj_pos, dims, self.p('table_z')):
                    _, min_width = grasp_from_bbox_projection(orientation, dims, approach_dir)
                    if min_width > self.p('gripper_width'):
                        self.get_logger().error(
                            f'Grasp infeasible for {self._current_target_name}: '
                            f'min hull width {min_width:.3f}m > gripper {self.p("gripper_width"):.3f}m, skip')
                        self._advance_act()
                        return
                else:
                    feasible, _, reason = check_grasp_feasibility(
                        orientation, dims, approach_dir, self.p('gripper_width'))
                    if not feasible:
                        self.get_logger().error(f'Grasp infeasible for {self._current_target_name}: {reason}, skip')
                        self._advance_act()
                        return

            with self._ee_lock:
                ee = self._ee_pose
            if ee is None:
                return
            tcp_pos = np.array([ee.pose.position.x,
                                ee.pose.position.y,
                                ee.pose.position.z], dtype=np.float64)

            if dims is not None and len(dims) >= 3:
                hit = ray_bbox_intersection(tcp_pos, obj_pos, orientation, dims)
                contact = hit[1] if hit else obj_pos
                d_start = hit[0] if hit else float(np.linalg.norm(obj_pos - tcp_pos))
            else:
                contact = obj_pos
                d_start = float(np.linalg.norm(obj_pos - tcp_pos))

            grip_target_pos = contact + approach_dir * self.p('grip_target_overshoot')
            gripper_axis = self.p('gripper_axis')
            approach_axis_idx = self.p('approach_axis_idx')
            grip_pos, grip_quat = build_grip_pose(
                approach_dir, self._grasp_line_dir, grip_target_pos,
                0.0, approach_axis_idx, gripper_axis, ee.pose.orientation)

            self._grip_target = PoseStamped()
            self._grip_target.header.frame_id = 'base_link'
            self._grip_target.header.stamp = self.get_clock().now().to_msg()
            self._grip_target.pose.position.x = grip_pos[0]
            self._grip_target.pose.position.y = grip_pos[1]
            self._grip_target.pose.position.z = grip_pos[2]
            self._grip_target.pose.orientation.x = grip_quat[0]
            self._grip_target.pose.orientation.y = grip_quat[1]
            self._grip_target.pose.orientation.z = grip_quat[2]
            self._grip_target.pose.orientation.w = grip_quat[3]
            self._grip_target = self._constraint.clamp_to_workspace(
                self._grip_target, ee)

            self._grip_start_d_surface = d_start
            self._grip_min_d_surface = float('inf')
            self._grip_min_d_surface_since = 0.0
            self._grip_phase = 1
            return

        if self._grip_phase == 1:
            with self._ee_lock:
                ee = self._ee_pose
            if ee is None or self._grip_target is None:
                return

            result = self._get_obj_in_base_link()
            if result is None:
                return
            obj_pos, orientation, dims = result
            tcp_pos = np.array([ee.pose.position.x,
                                ee.pose.position.y,
                                ee.pose.position.z], dtype=np.float64)

            if dims is not None and len(dims) >= 3:
                hit = ray_bbox_intersection(tcp_pos, obj_pos, orientation, dims)
                d_surface = hit[0] if hit else float('inf')
            else:
                d_surface = float(np.linalg.norm(obj_pos - tcp_pos))

            hit_min = d_surface <= grip_tol[0]
            hit_max = d_surface <= grip_tol[1]

            now = time.monotonic()
            if d_surface < self._grip_min_d_surface - 0.001:
                self._grip_min_d_surface = d_surface
                self._grip_min_d_surface_since = now

            stalled = (now - self._grip_min_d_surface_since > self.p('grip_stall_timeout'))
            blocked = self._constraint.is_segment_blocked(ee, self._grip_target)

            if hit_min or (hit_max and (stalled or blocked)):
                self._publish_arm_cmd('stop', PoseStamped())
                self._actual_descent = max(0.0, self._grip_start_d_surface - d_surface)
                self.get_logger().info(
                    f'Grip triggered: d_surface={d_surface:.3f}m '
                    f'(tol=[{grip_tol[0]:.3f},{grip_tol[1]:.3f}]), '
                    f'descent={self._actual_descent:.3f}m')
                self._gripper_cmd_pending = ''
                self._send_gripper(True)
                if hasattr(self, '_ee_last_pos'):
                    del self._ee_last_pos
                self._grip_phase = 2
                return

            self._publish_arm_cmd_goto(self._grip_target)
            return

        if self._grip_phase == 2:
            if not self._gripper_is_closed:
                if time.monotonic() - self._gripper_cmd_sent_at > self.p('gripper_grip_check_timeout'):
                    self.get_logger().warning('Grip timeout. Proceeding to lift.')
                else:
                    return

            with self._ee_lock:
                ee = self._ee_pose
            if ee is None:
                return

            result = self._get_obj_in_base_link()
            margin = 0.0
            if result is not None:
                obj_pos, _orientation, dims = result
                if dims is not None and len(dims) >= 3 and is_on_table(obj_pos, dims, self.p('table_z')):
                    margin = self.p('table_lift_margin')

            self._grip_lift_target = PoseStamped()
            self._grip_lift_target.header.frame_id = 'base_link'
            self._grip_lift_target.header.stamp = self.get_clock().now().to_msg()
            self._grip_lift_target.pose.position.x = ee.pose.position.x - approach_dir[0] * (self._actual_descent + margin)
            self._grip_lift_target.pose.position.y = ee.pose.position.y - approach_dir[1] * (self._actual_descent + margin)
            self._grip_lift_target.pose.position.z = ee.pose.position.z - approach_dir[2] * (self._actual_descent + margin)
            self._grip_lift_target.pose.orientation = ee.pose.orientation
            self._publish_arm_cmd_goto(self._grip_lift_target)
            self.get_logger().info(
                f'Grip lift: undo_descent={self._actual_descent:.3f}m + margin={margin:.3f}m')
            if hasattr(self, '_ee_last_pos'):
                del self._ee_last_pos
            self._grip_phase = 3
            return

        if self._grip_phase == 3:
            with self._ee_lock:
                ee = self._ee_pose
            if ee is None or not hasattr(self, '_grip_lift_target'):
                return
            t = self._grip_lift_target.pose.position
            dx = ee.pose.position.x - t.x
            dy = ee.pose.position.y - t.y
            dz = ee.pose.position.z - t.z
            dist_to_target = math.sqrt(dx*dx + dy*dy + dz*dz)
            stable = self._check_ee_stable(ee, timeout=0.5)
            at_ceiling = self._constraint.is_segment_blocked(ee, self._grip_lift_target)
            if (dist_to_target < 0.03 and stable) or (at_ceiling and stable):
                self.get_logger().info('Grip done')
                if hasattr(self, '_ee_last_pos'):
                    del self._ee_last_pos
                self._grip_phase = 0
                self._grip_target = None
                self._grip_lift_target = None
                self._advance_act()
            return

    def _step_releasing(self):
        if self._grip_phase == 0:
            if not self._gripper_is_open:
                self._send_gripper(False)
                if time.monotonic() - self._gripper_cmd_sent_at > self.p('gripper_release_check_timeout'):
                    self.get_logger().warning('Release timeout. Proceeding to lift.')
                else:
                    return
            self._grip_phase = 1
            return

        if self._grip_phase == 1:
            with self._ee_lock:
                ee = self._ee_pose
            if ee is None:
                return
            approach_dir = getattr(self, '_approach_dir',
                                   np.array([0.0, 0.0, -1.0], dtype=np.float64))
            margin = self.p('table_lift_margin')
            self._release_lift_target = PoseStamped()
            self._release_lift_target.header.frame_id = 'base_link'
            self._release_lift_target.header.stamp = self.get_clock().now().to_msg()
            self._release_lift_target.pose.position.x = ee.pose.position.x - approach_dir[0] * (self._actual_descent + margin)
            self._release_lift_target.pose.position.y = ee.pose.position.y - approach_dir[1] * (self._actual_descent + margin)
            self._release_lift_target.pose.position.z = ee.pose.position.z - approach_dir[2] * (self._actual_descent + margin)
            self._release_lift_target.pose.orientation = ee.pose.orientation
            self._publish_arm_cmd_goto(self._release_lift_target)
            self.get_logger().info(
                f'Release lift: undo_descent={self._actual_descent:.3f}m + margin={margin:.3f}m')
            if hasattr(self, '_ee_last_pos'):
                del self._ee_last_pos
            self._grip_phase = 2
            return

        if self._grip_phase == 2:
            with self._ee_lock:
                ee = self._ee_pose
            if ee is None or not hasattr(self, '_release_lift_target'):
                return
            t = self._release_lift_target.pose.position
            dx = ee.pose.position.x - t.x
            dy = ee.pose.position.y - t.y
            dz = ee.pose.position.z - t.z
            dist_to_target = math.sqrt(dx*dx + dy*dy + dz*dz)
            stable = self._check_ee_stable(ee, timeout=0.5)
            at_ceiling = self._constraint.is_segment_blocked(ee, self._release_lift_target)
            if (dist_to_target < 0.03 and stable) or (at_ceiling and stable):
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
            self._stable_start_obj_pt = None
            self._track_count = 0
            self._track_last_log = 0.0
            self._out_of_workspace_since = 0.0
            self._lock_xy_since = 0.0
            self._moving_start_time = time.monotonic()
            self._warmup_done = False
            self._set_state(State.MOVING)
        elif action_type == 'grip':
            self._set_state(State.GRIPPING)
        elif action_type == 'release':
            self._set_state(State.RELEASING)
        elif action_type == 'moveOut':
            self.get_logger().info(f'moveOut: skip (no target)')
            self._advance_act()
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

        self.get_logger().info(f'Received new task from VLM (preempt): acts={acts}')
        
        # 清空本地位姿缓存，防止前一任务的历史位姿对新任务产生干扰
        self._pose_manager.clear()

        # 1. Store the new task acts in _pending_acts
        with self._acts_lock:
            self._pending_acts = acts
        
        # 2. Reset the gohome publish count so we re-publish the gohome target
        self._gohome_pub_count = 0
        
        # 3. Immediately transition to GOHOME state to stop current movement and go home.
        #    Don't stop tracking — the new task needs the Kalman/FP to keep running.
        self._set_state(State.GOHOME, stop_tracking=False)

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

    @staticmethod
    def _apply_tf(tf, pos, quat):
        r = tf.rotation
        t = tf.translation
        p = np.array([pos[0], pos[1], pos[2], 1.0], dtype=np.float64)
        M = np.eye(4, dtype=np.float64)
        M[0, 0] = 1.0 - 2.0*(r.y*r.y + r.z*r.z)
        M[0, 1] = 2.0*(r.x*r.y - r.z*r.w)
        M[0, 2] = 2.0*(r.x*r.z + r.y*r.w)
        M[0, 3] = t.x
        M[1, 0] = 2.0*(r.x*r.y + r.z*r.w)
        M[1, 1] = 1.0 - 2.0*(r.x*r.x + r.z*r.z)
        M[1, 2] = 2.0*(r.y*r.z - r.x*r.w)
        M[1, 3] = t.y
        M[2, 0] = 2.0*(r.x*r.z - r.y*r.w)
        M[2, 1] = 2.0*(r.y*r.z + r.x*r.w)
        M[2, 2] = 1.0 - 2.0*(r.x*r.x + r.y*r.y)
        M[2, 3] = t.z
        p_out = M @ p
        q_in = np.array([quat.x, quat.y, quat.z, quat.w], dtype=np.float64)
        q_tf = np.array([r.x, r.y, r.z, r.w], dtype=np.float64)
        q_out = _quat_multiply(q_tf, q_in)
        return p_out[:3], q_out

    def _get_obj_in_base_link(self):
        obj_pose = self._pose_manager.get_pose(
            self._current_target_name, self.p('pose_timeout_sec'))
        if obj_pose is None:
            return None
        obj = obj_pose.pose.position
        orientation = obj_pose.pose.orientation
        obj_pos = np.array([obj.x, obj.y, obj.z], dtype=np.float64)
        dims = self._pose_manager.get_dims(self._current_target_name)
        obj_frame = self._pose_manager.get_frame(self._current_target_name)
        if obj_frame != 'base_link':
            try:
                tf_t = self._tf_buffer.lookup_transform(
                    'base_link', obj_frame, rclpy.time.Time())
                obj_pos, quat = self._apply_tf(tf_t.transform, obj_pos, orientation)
                orientation = Quaternion()
                orientation.x = quat[0]; orientation.y = quat[1]
                orientation.z = quat[2]; orientation.w = quat[3]
            except Exception as e:
                self.get_logger().warning(
                    f'TF transform {obj_frame}→base_link failed: {e}',
                    throttle_duration_sec=5.0)
        return obj_pos, orientation, dims


def main(args=None):
    rclpy.init(args=args)
    node = GlobalPlannerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
if __name__ == '__main__':
    main()
