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
import tf2_ros

from geometry_msgs.msg import Quaternion

from magpie_interfaces.msg import ArmCmd
from magpie_interfaces.srv import StopTracking

from .task_parser import parse_task_json
from .pose_manager import PoseManager
from .constraint import Constraint
from .axis_align import (compute_approach_axis, compute_approach_axis_v3,
                          check_grasp_feasibility, build_grip_pose,
                          quaternion_to_axes, ray_bbox_intersection,
                          is_on_table)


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
        self._obj_dims: dict[str, list] = {}
        self._act_index = 0
        self._current_target_name: str = ''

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

        self._actual_descent = 0.0
        self._grip_start_d_para = 0.0
        self._grip_min_d_para = float('inf')
        self._grip_min_d_para_since = 0.0
        self._lift_direction = [0.0, 0.0, 0.0]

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
        self.declare_parameter('grip_depth', 0.0)
        self.declare_parameter('gripper_width', 0.14)
        self.declare_parameter('kalman_warmup_frames', 10)
        self.declare_parameter('gripper_axis', 0)
        self.declare_parameter('grip_target_overshoot', 0.5)
        self.declare_parameter('max_approach_tilt_deg', 45.0)
        self.declare_parameter('table_z', 0.0)
        self.declare_parameter('table_lift_margin', 0.10)
        self.declare_parameter('ee_is_close_dist_tol', 0.06)
        self.declare_parameter('ee_obj_grip_dist_tol', [0.165, 0.24])
        self.declare_parameter('grip_stall_timeout', 0.5)
        self.declare_parameter('use_dynamic_orientation', True)
        self.declare_parameter('orientation_change_threshold', 0.1)
        self.declare_parameter('pose_timeout_sec', 3.0)
        self.declare_parameter('pose_wait_timeout_sec', 5.0)
        self.declare_parameter('move_to_timeout_sec', 20.0)
        self.declare_parameter('arm_cmd_rate', 50.0)
        self.declare_parameter('move_to_stable_thresh', 0.02)
        self.declare_parameter('move_to_stable_timeout', 3.0)
        self.declare_parameter('debug_tracking', False)
        self.declare_parameter('debug_timing', False)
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

    def _compute_approach(self, orientation, obj_pose):
        """Return (approach_axis, grasp_x, feasible, reason) or None on fatal.

        Uses v3 TCP-position-driven axis selection + grasp feasibility check.
        """
        obj_pos = np.array([obj_pose.pose.position.x,
                            obj_pose.pose.position.y,
                            obj_pose.pose.position.z], dtype=np.float64)
        with self._ee_lock:
            ee = self._ee_pose
        if ee is None:
            tcp_pos = obj_pos + np.array([0.0, 0.0, 0.3], dtype=np.float64)
        else:
            tcp_pos = np.array([ee.pose.position.x,
                                ee.pose.position.y,
                                ee.pose.position.z], dtype=np.float64)
        dims = self._obj_dims.get(self._current_target_name)
        if dims is None or len(dims) < 3:
            approach = np.array([0.0, 0.0, -1.0], dtype=np.float64)
            return approach, np.array([1.0, 0.0, 0.0]), False, "no dims, fallback Z-down"

        on_table = is_on_table(obj_pos, dims, self.p('table_z'))
        approach, axis_idx, sign = compute_approach_axis_v3(
            orientation, obj_pos, tcp_pos, on_table,
            self.p('max_approach_tilt_deg'))

        feasible, grasp_x, reason = check_grasp_feasibility(
            orientation, dims, approach, self.p('gripper_width'))
        if not feasible:
            self.get_logger().error(f'Grasp infeasible for {self._current_target_name}: {reason}')
            self._set_state(State.GOHOME)
            return None

        return approach, grasp_x, True, reason

    def _build_track_pose(self, obj_pose: PoseStamped) -> PoseStamped:
        target = PoseStamped()
        target.header.frame_id = obj_pose.header.frame_id
        target.header.stamp = obj_pose.header.stamp

        obj = obj_pose.pose.position
        orientation = obj_pose.pose.orientation
        obj_pos = np.array([obj.x, obj.y, obj.z], dtype=np.float64)

        result = self._compute_approach(orientation, obj_pose)
        if result is None:
            approach = np.array([0.0, 0.0, -1.0], dtype=np.float64)
            grasp_x = np.array([1.0, 0.0, 0.0], dtype=np.float64)
        else:
            approach, grasp_x, _, _ = result
        self._current_approach_axis = approach

        dims = self._obj_dims.get(self._current_target_name)
        with self._ee_lock:
            ee = self._ee_pose
        if ee is not None and dims is not None and len(dims) >= 3:
            tcp_pos = np.array([ee.pose.position.x,
                                ee.pose.position.y,
                                ee.pose.position.z], dtype=np.float64)
            hit = ray_bbox_intersection(tcp_pos, obj_pos, orientation, dims)
            ref_point = hit[1] if hit else obj_pos
        else:
            ref_point = obj_pos

        hover_height = self.p('hover_height')
        target.pose.position.x = ref_point[0] + approach[0] * hover_height
        target.pose.position.y = ref_point[1] + approach[1] * hover_height
        target.pose.position.z = ref_point[2] + approach[2] * hover_height

        if self.p('use_dynamic_orientation'):
            _, quat = build_grip_pose(approach, grasp_x, np.zeros(3), 0.0,
                                        gripper_axis=self.p('gripper_axis'))
            target.pose.orientation.x = quat[0]
            target.pose.orientation.y = quat[1]
            target.pose.orientation.z = quat[2]
            target.pose.orientation.w = quat[3]

        return target

    def _get_approach_axis(self):
        return getattr(self, '_current_approach_axis',
                       np.array([0.0, 0.0, -1.0], dtype=np.float64))

    def _setup_pub_sub(self):
        cb = MutuallyExclusiveCallbackGroup()

        self._arm_cmd_pub = self.create_publisher(
            ArmCmd, self.p('arm_cmd_topic'), 10)
        self._gripper_pub = self.create_publisher(
            Bool, self.p('gripper_topic'), 10)
        self._state_pub = self.create_publisher(
            String, self.p('state_topic'), 10)

        self._tracking_stop_client = self.create_client(
            StopTracking, '/tracking/stop')
        self._kalman_stop_client = self.create_client(
            StopTracking, '/kalman/stop')
        self._object_pose_stop_client = self.create_client(
            StopTracking, '/object_pose/stop')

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

        if self._gohome_pub_count < 3:
            self._send_gripper(False)
            self._gohome_pub_count = 3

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

        # ── Kalman warmup: wait for N stable frames before moving ──
        warmup = self.p('kalman_warmup_frames')
        if self._track_count < warmup:
            obj_pose = self._pose_manager.get_pose(
                self._current_target_name, self.p('pose_timeout_sec'))
            if obj_pose is not None:
                self._track_count += 1
                if self._track_count == 1:
                    self.get_logger().info(
                        f'Kalman warmup: waiting for {warmup} stable frames '
                        f'({self._track_count}/{warmup})')
                elif self._track_count % 5 == 0:
                    self.get_logger().info(
                        f'Kalman warmup: {self._track_count}/{warmup}')
                self._last_pose_time = time.monotonic()
            if self._track_count < warmup:
                return
            self.get_logger().info('Kalman warmup complete, starting moveTo')
            self._deadline = time.monotonic() + self.p('move_to_timeout_sec')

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

        # 计算法平面内垂轴距离（以目标位姿为参考，包含 approach 偏移）
        axis = self._get_approach_axis()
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
            if debug:
                self.get_logger().info(
                    f'[track] stable check: perp_dist={perp_dist:.3f} tol={self.p("ee_is_close_dist_tol"):.3f}')
            if close_enough:
                self.get_logger().info(
                    f'Object stable for {stable_dur:.1f}s → advance')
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

        if self._grip_phase == 0:
            if hasattr(self, '_ee_last_pos'):
                del self._ee_last_pos
            obj_pose = self._pose_manager.get_pose(
                self._current_target_name, self.p('pose_timeout_sec'))
            if obj_pose is None:
                self.get_logger().warning('Grip: no pose for descend')
                self._set_state(State.GOHOME)
                return

            obj = obj_pose.pose.position
            orientation = obj_pose.pose.orientation
            obj_pos = np.array([obj.x, obj.y, obj.z], dtype=np.float64)
            dims = self._obj_dims.get(self._current_target_name)

            result = self._compute_approach(orientation, obj_pose)
            if result is None:
                return
            approach, grasp_x, _, _ = result
            self._grip_approach_axis = approach

            with self._ee_lock:
                ee = self._ee_pose
            if ee is None:
                return
            tcp_pos = np.array([ee.pose.position.x,
                                ee.pose.position.y,
                                ee.pose.position.z], dtype=np.float64)

            # bbox surface contact point (fallback to obj centre)
            if dims is not None and len(dims) >= 3:
                hit = ray_bbox_intersection(tcp_pos, obj_pos, orientation, dims)
                contact = hit[1] if hit else obj_pos
                d_start = hit[0] if hit else float(np.linalg.norm(obj_pos - tcp_pos))
            else:
                contact = obj_pos
                d_start = float(np.linalg.norm(obj_pos - tcp_pos))

            # grip target: large overshoot along approach, workspace will clamp
            grip_target_pos = contact + approach * self.p('grip_target_overshoot')
            grip_pos, grip_quat = build_grip_pose(
                approach, grasp_x, grip_target_pos,
                current_ee_quat=ee.pose.orientation,
                gripper_axis=self.p('gripper_axis'))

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
            self._grip_descend_obj_pos = obj_pos.copy()
            self._grip_descend_dims = dims
            v = [ee.pose.position.x - obj.x,
                 ee.pose.position.y - obj.y,
                 ee.pose.position.z - obj.z]
            norm = math.sqrt(v[0]**2 + v[1]**2 + v[2]**2)
            if norm > 1e-6:
                self._lift_direction = [v[0]/norm, v[1]/norm, v[2]/norm]
            else:
                self._lift_direction = [0.0, 0.0, 1.0]

            self.get_logger().info(
                f'Grip descend start: d_start={d_start:.3f}m, '
                f'approach=({approach[0]:.2f},{approach[1]:.2f},{approach[2]:.2f})')
            self._grip_min_d_surface = float('inf')
            self._grip_min_d_surface_since = 0.0
            self._grip_phase = 1
            return

        if self._grip_phase == 1:
            with self._ee_lock:
                ee = self._ee_pose
            if ee is None or self._grip_target is None:
                return

            obj_pose = self._pose_manager.get_pose(
                self._current_target_name, self.p('pose_timeout_sec'))
            if obj_pose is None:
                return
            obj = obj_pose.pose.position
            orientation = obj_pose.pose.orientation
            obj_pos = np.array([obj.x, obj.y, obj.z], dtype=np.float64)
            dims = self._obj_dims.get(self._current_target_name)
            tcp_pos = np.array([ee.pose.position.x,
                                ee.pose.position.y,
                                ee.pose.position.z], dtype=np.float64)
            axis = getattr(self, '_grip_approach_axis', [0.0, 0.0, -1.0])

            # d_surface: Euclidean distance along TCP→obj ray to bbox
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

            axis = getattr(self, '_grip_approach_axis', [0.0, 0.0, -1.0])

            # table objects get extra lift margin
            obj_pos = getattr(self, '_grip_descend_obj_pos', np.zeros(3))
            dims = getattr(self, '_grip_descend_dims', None)
            if dims is not None and len(dims) >= 3 and is_on_table(obj_pos, dims, self.p('table_z')):
                margin = self.p('table_lift_margin')
            else:
                margin = 0.0

            self._grip_lift_target = PoseStamped()
            self._grip_lift_target.header.frame_id = 'base_link'
            self._grip_lift_target.header.stamp = self.get_clock().now().to_msg()
            self._grip_lift_target.pose.position.x = ee.pose.position.x - axis[0] * self._actual_descent + self._lift_direction[0] * margin
            self._grip_lift_target.pose.position.y = ee.pose.position.y - axis[1] * self._actual_descent + self._lift_direction[1] * margin
            self._grip_lift_target.pose.position.z = ee.pose.position.z - axis[2] * self._actual_descent + self._lift_direction[2] * margin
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
            axis = self._get_approach_axis()
            margin = self.p('table_lift_margin')
            self._release_lift_target = PoseStamped()
            self._release_lift_target.header.frame_id = 'base_link'
            self._release_lift_target.header.stamp = self.get_clock().now().to_msg()
            self._release_lift_target.pose.position.x = ee.pose.position.x - axis[0] * self._actual_descent + self._lift_direction[0] * margin
            self._release_lift_target.pose.position.y = ee.pose.position.y - axis[1] * self._actual_descent + self._lift_direction[1] * margin
            self._release_lift_target.pose.position.z = ee.pose.position.z - axis[2] * self._actual_descent + self._lift_direction[2] * margin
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

        self.get_logger().info(f'Received new task from VLM (preempt): acts={acts}')
        
        # 清空本地位姿缓存，防止前一任务的历史位姿对新任务产生干扰
        self._pose_manager.clear()

        # 1. Store the new task acts in _pending_acts
        with self._acts_lock:
            self._pending_acts = acts
        
        # 2. Reset the gohome publish count so we re-publish the gohome target
        self._gohome_pub_count = 0
        
        # 3. Immediately transition to GOHOME state to stop current movement and go home.
        #    Always stop tracking here — with FoundationPose coordinator, VLM calls
        #    /foundation_pose/init (async), so stale Kalman data must be cleared for
        #    warmup to wait for fresh coordinator output.
        self._set_state(State.GOHOME, stop_tracking=True)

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
