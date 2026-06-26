#!/usr/bin/env python3
"""
UR5 RTDE Controller Node

通过 RTDE (TCP:30004, 500Hz) 直接控制 UR5:
- /arm_cmd Topic 订阅:
  - control_mode="cartesian": mode="track" → servoL (实时流式跟踪)
  - control_mode="joint":     mode="track" → IK → Ruckig joint → servoJ
- 发布 /ur_rtde_controller/joint_states 和 /ur_rtde_controller/tcp_pose 及 TF

连接管理 & servo/IK 互斥由 RTDESession (rtde_session.py) 封装。
"""

import math
import time
import threading

import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.duration import Duration

from magpie_interfaces.msg import ArmCmd
from sensor_msgs.msg import JointState
from geometry_msgs.msg import PoseStamped, TransformStamped
import tf2_ros

from .ruckig_interpolator import RuckigInterpolator, JointRuckigInterpolator
from .rtde_session import RTDESession


JOINT_NAMES = [
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
]


def quat_to_axis_angle(qx, qy, qz, qw):
    w = max(-1.0, min(1.0, float(qw)))
    angle = 2.0 * math.acos(w)
    s = math.sqrt(1.0 - w * w)
    if s < 1e-8:
        return (0.0, 0.0, 0.0)
    return (
        float(qx) / s * angle,
        float(qy) / s * angle,
        float(qz) / s * angle,
    )


class URRTDEControllerNode(Node):

    def __init__(self):
        super().__init__("ur_rtde_controller_node")

        self.declare_parameter("robot_ip", "192.168.10.174")
        self.declare_parameter("speed", 0.25)
        self.declare_parameter("acceleration", 1.2)
        self.declare_parameter("timeout_sec", 30.0)
        self.declare_parameter("frame_id", "base_link")
        self.declare_parameter("reconnect_attempts", 5)
        self.declare_parameter("reconnect_delay_sec", 3.0)
        self.declare_parameter("servol_lookahead_time", 0.20)
        self.declare_parameter("servol_gain", 300.0)
        self.declare_parameter("servo_speed", 0.5)
        self.declare_parameter("servo_time", 0.04)
        self.declare_parameter("servo_control_rate", 125.0)
        self.declare_parameter("ruckig_max_velocity", [0.5, 0.5, 0.5, 0.5, 0.5, 0.5])
        self.declare_parameter("ruckig_max_acceleration", [5.0, 5.0, 5.0, 5.0, 5.0, 5.0])
        self.declare_parameter("ruckig_max_jerk", [5.0, 5.0, 5.0, 5.0, 5.0, 5.0])
        self.declare_parameter("debug_replan", False)
        self.declare_parameter("debug_timing", False)
        self.declare_parameter("debug_servo", False)
        self.declare_parameter("debug_stop", False)

        # ── Joint control (servoJ) parameters ─────────────────────────
        self.declare_parameter("control_mode", "cartesian")  # "cartesian" | "joint"
        self.declare_parameter("joint_ruckig_max_velocity", [3.14]*6)    # rad/s
        self.declare_parameter("joint_ruckig_max_acceleration", [15.0]*6)  # rad/s²
        self.declare_parameter("joint_ruckig_max_jerk", [50.0]*6)        # rad/s³
        self.declare_parameter("ik_max_error", 0.0)        # max IK error, 0 = use UR default
        self.declare_parameter("ik_jump_reject_rad", 1.0)  # reject IK solution if > N rad from prev
        self.declare_parameter("ik_solver_type", "local")  # "local" | "ur_rtde" | "trac_ik"

        self._robot_ip = self.get_parameter("robot_ip").value
        self._speed = self.get_parameter("speed").value
        self._accel = self.get_parameter("acceleration").value
        self._timeout = self.get_parameter("timeout_sec").value
        self._frame_id = self.get_parameter("frame_id").value
        self._reconnect_attempts = self.get_parameter("reconnect_attempts").value
        self._reconnect_delay = self.get_parameter("reconnect_delay_sec").value
        self._servol_lookahead = self.get_parameter("servol_lookahead_time").value
        self._servol_gain = self.get_parameter("servol_gain").value
        self._servo_speed = self.get_parameter("servo_speed").value
        self._servo_time = self.get_parameter("servo_time").value
        self._servo_rate = self.get_parameter("servo_control_rate").value
        self._debug_replan = self.get_parameter("debug_replan").value
        self._debug_timing = self.get_parameter("debug_timing").value
        self._debug_servo = self.get_parameter("debug_servo").value
        self._debug_stop = self.get_parameter("debug_stop").value

        # Control mode (must be read before creating RTDESession,
        # because connect() is called during session creation)
        self._control_mode = self.get_parameter("control_mode").value
        if self._control_mode not in ("cartesian", "joint"):
            self.get_logger().warn(
                f"Unknown control_mode '{self._control_mode}', falling back to 'cartesian'"
            )
            self._control_mode = "cartesian"

        self._ik_solver_type = self.get_parameter("ik_solver_type").value

        # RTDE Session — 封装单连接 + servo/IK 互斥
        self._session = RTDESession(
            robot_ip=self._robot_ip,
            accel=self._accel,
            reconnect_attempts=self._reconnect_attempts,
            reconnect_delay=self._reconnect_delay,
            ik_solver_type=self._ik_solver_type,
            logger=self.get_logger(),
        )
        self._session.connect()

        self._ruckig_lock = threading.Lock()

        # Cartesian Ruckig (always created for backward compatibility / Cartesian mode)
        self._ruckig = RuckigInterpolator(
            control_period=1.0 / self._servo_rate,
            max_velocity=self.get_parameter("ruckig_max_velocity").value,
            max_acceleration=self.get_parameter("ruckig_max_acceleration").value,
            max_jerk=self.get_parameter("ruckig_max_jerk").value,
        )

        # Joint-space ruckig (created only in joint mode)
        self._joint_ruckig: JointRuckigInterpolator | None = None
        self._joint_ruckig_lock = threading.Lock()
        if self._control_mode == "joint":
            self._joint_ruckig = JointRuckigInterpolator(
                control_period=1.0 / self._servo_rate,
                max_velocity=self.get_parameter("joint_ruckig_max_velocity").value,
                max_acceleration=self.get_parameter("joint_ruckig_max_acceleration").value,
                max_jerk=self.get_parameter("joint_ruckig_max_jerk").value,
            )

        # Pending Cartesian target (joint mode: written by callback, consumed by servo thread)
        self._pending_cart_target: list[float] | None = None
        self._pending_target_lock = threading.Lock()
        self._last_ik_joints: list[float] | None = None  # for jump rejection
        self._last_servo_cart_target: list[float] | None = None  # servo-thread-local
        self._last_ik_cart_target: list[float] | None = None  # IK dedup: skip if target unchanged
        self._ik_consecutive_fails = 0
        self._ik_max_error = self.get_parameter("ik_max_error").value
        self._ik_jump_reject = self.get_parameter("ik_jump_reject_rad").value

        self._arm_cmd_sub = self.create_subscription(
            ArmCmd, "/arm_cmd", self._arm_cmd_cb, 10
        )
        self._track_count = 0
        self._track_last_log = 0.0
        self._debug_last_target = None
        self._debug_last_interp = None
        self._debug_servo_count = 0
        self._debug_cb_time = 0.0  # last arm_cmd receipt time (monotonic)

        self._servo_target = None
        self._servo_target_lock = threading.Lock()
        self._servo_running = False
        self._last_cmd_pose = None

        self._servo_thread_stop = threading.Event()
        self._servo_thread_obj = threading.Thread(
            target=self._servo_thread, daemon=True)
        self._servo_thread_obj.start()

        self._js_pub = self.create_publisher(
            JointState, "/ur_rtde_controller/joint_states", 10
        )
        self._tcp_pub = self.create_publisher(
            PoseStamped, "/ur_rtde_controller/tcp_pose", 10
        )
        self._tf_broadcaster = tf2_ros.TransformBroadcaster(self)
        self.create_timer(0.05, self._publish_state)

        self.get_logger().info(
            f"UR5 RTDE Controller started. "
            f"robot_ip={self._robot_ip}, speed={self._speed}m/s, "
            f"accel={self._accel}m/s², timeout={self._timeout}s, "
            f"control_mode={self._control_mode}"
        )

    # ── State publishers ─────────────────────────────────────

    def _init_ruckig_with_current_pose(self):
        tcp = self._session.get_actual_tcp_pose()
        if tcp is None:
            return False
        try:
            self._ruckig.set_initial(list(tcp[:6]))
            self._debug_last_interp = None
            self._last_cmd_pose = None
            self.get_logger().info(
                f"Ruckig initialized at "
                f"pos=({tcp[0]:.3f},{tcp[1]:.3f},{tcp[2]:.3f})")
            return True
        except Exception as e:
            self.get_logger().warning(f"Failed to init Ruckig: {e}")
        return False

    def _publish_state(self):
        tcp = self._session.get_actual_tcp_pose()
        q = self._session.get_actual_q()

        if tcp is not None:
            msg = PoseStamped()
            msg.header.frame_id = self._frame_id
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.pose.position.x = float(tcp[0])
            msg.pose.position.y = float(tcp[1])
            msg.pose.position.z = float(tcp[2])

            aa_norm = math.sqrt(
                tcp[3] * tcp[3] + tcp[4] * tcp[4] + tcp[5] * tcp[5]
            )
            if aa_norm < 1e-10:
                msg.pose.orientation.w = 1.0
                msg.pose.orientation.x = 0.0
                msg.pose.orientation.y = 0.0
                msg.pose.orientation.z = 0.0
            else:
                half = aa_norm * 0.5
                s = math.sin(half) / aa_norm
                msg.pose.orientation.w = math.cos(half)
                msg.pose.orientation.x = float(tcp[3]) * s
                msg.pose.orientation.y = float(tcp[4]) * s
                msg.pose.orientation.z = float(tcp[5]) * s
            self._tcp_pub.publish(msg)

            tf_msg = TransformStamped()
            tf_msg.header.stamp = msg.header.stamp
            tf_msg.header.frame_id = self._frame_id
            tf_msg.child_frame_id = "right_arm_flange_link"
            tf_msg.transform.translation.x = msg.pose.position.x
            tf_msg.transform.translation.y = msg.pose.position.y
            tf_msg.transform.translation.z = msg.pose.position.z
            tf_msg.transform.rotation = msg.pose.orientation
            self._tf_broadcaster.sendTransform(tf_msg)

        if q is not None:
            js = JointState()
            js.header.stamp = self.get_clock().now().to_msg()
            js.name = JOINT_NAMES
            js.position = [float(v) for v in q[:6]]
            self._js_pub.publish(js)

    # ── ArmCmd subscriber ────────────────────────────────────

    def _arm_cmd_cb(self, msg: ArmCmd):
        if not self._session.connected:
            self.get_logger().warning("arm_cmd ignored: RTDE not connected")
            return

        target = msg.target_pose
        aa = quat_to_axis_angle(
            target.pose.orientation.x,
            target.pose.orientation.y,
            target.pose.orientation.z,
            target.pose.orientation.w,
        )
        target_vec = [
            target.pose.position.x,
            target.pose.position.y,
            target.pose.position.z,
            aa[0], aa[1], aa[2],
        ]

        if msg.mode in ("track", "goto"):
            if self._control_mode == "joint":
                with self._pending_target_lock:
                    self._pending_cart_target = target_vec
                self._servo_running = True
                if self._debug_timing:
                    self._debug_cb_time = time.monotonic()

                if self._debug_replan:
                    if self._debug_last_target is not None:
                        dpos = math.sqrt(
                            (target_vec[0] - self._debug_last_target[0]) ** 2 +
                            (target_vec[1] - self._debug_last_target[1]) ** 2 +
                            (target_vec[2] - self._debug_last_target[2]) ** 2)
                        if dpos > 0.001:
                            self.get_logger().info(
                                f'[joint-replan] target Δ={dpos*1000:.1f}mm  '
                                f'new=({target_vec[0]:.4f},{target_vec[1]:.4f},{target_vec[2]:.4f})')
                    self._debug_last_target = list(target_vec)
            else:
                # Cartesian mode
                with self._ruckig_lock:
                    if not self._ruckig.initialized:
                        self._init_ruckig_with_current_pose()
                    if self._ruckig.initialized:
                        self._ruckig.set_target(target_vec)
                with self._servo_target_lock:
                    self._servo_target = target_vec
                self._servo_running = True

                if self._debug_replan:
                    if self._debug_last_target is not None:
                        dpos = math.sqrt(
                            (target_vec[0] - self._debug_last_target[0]) ** 2 +
                            (target_vec[1] - self._debug_last_target[1]) ** 2 +
                            (target_vec[2] - self._debug_last_target[2]) ** 2)
                        if dpos > 0.001:
                            self.get_logger().info(
                                f'[replan] target Δ={dpos*1000:.1f}mm  '
                                f'new=({target_vec[0]:.4f},{target_vec[1]:.4f},{target_vec[2]:.4f})')
                    self._debug_last_target = list(target_vec)
        elif msg.mode == "stop":
            if self._debug_stop:
                self.get_logger().info('[stop] received')
            self._servo_running = False
            self._last_cmd_pose = None
            with self._pending_target_lock:
                self._pending_cart_target = None
            self._ik_consecutive_fails = 0
            if self._control_mode == "joint" and self._joint_ruckig is not None:
                with self._joint_ruckig_lock:
                    self._joint_ruckig._init = False
            else:
                with self._ruckig_lock:
                    self._ruckig._init = False
            self._session.stop_servo()
            if self._debug_stop:
                self.get_logger().info('[stop] servo stopped')
        else:
            self.get_logger().warning(f"Unknown arm_cmd mode: '{msg.mode}'")

    # ── Servo thread ─────────────────────────────────────────

    def _servo_thread(self):
        while not self._servo_thread_stop.is_set():
            if not self._servo_running:
                time.sleep(0.01)
                continue

            if not self._session.connected:
                time.sleep(0.1)
                continue

            # Joint mode path
            if self._control_mode == "joint":
                self._servo_joint_loop()
                continue

            # Cartesian mode path
            with self._ruckig_lock:
                if self._ruckig.initialized:
                    interp_pose = self._ruckig.step()
                else:
                    interp_pose = None

            if interp_pose is None:
                with self._servo_target_lock:
                    interp_pose = list(self._servo_target) if self._servo_target is not None else None
            if interp_pose is None:
                time.sleep(0.01)
                continue

            try:
                # 180° axis-angle continuity protection
                if self._last_cmd_pose is None:
                    self._last_cmd_pose = list(interp_pose)
                else:
                    rx, ry, rz = interp_pose[3], interp_pose[4], interp_pose[5]
                    prx, pry, prz = self._last_cmd_pose[3], self._last_cmd_pose[4], self._last_cmd_pose[5]
                    if (rx * prx + ry * pry + rz * prz) < 0:
                        len_v = math.sqrt(rx*rx + ry*ry + rz*rz)
                        len_p = math.sqrt(prx*prx + pry*pry + prz*prz)
                        if len_v > 3.0 and len_p > 3.0:
                            interp_pose[3] = -rx
                            interp_pose[4] = -ry
                            interp_pose[5] = -rz
                    self._last_cmd_pose = list(interp_pose)

                sess = self._session
                t_start = sess.begin_servo_cycle()
                ok = sess.servo_j(interp_pose, self._servo_speed, self._accel,
                                  self._servo_time, self._servol_lookahead,
                                  self._servol_gain)
                sess.end_servo_cycle(t_start)

                self._track_count += 1
                self._debug_servo_count += 1
                now = time.monotonic()
                if now - self._track_last_log > 1.0:
                    self.get_logger().info(
                        f"servoL #{self._track_count} ok={ok}: "
                        f"pos=({interp_pose[0]:.3f},{interp_pose[1]:.3f},{interp_pose[2]:.3f})")
                    self._track_last_log = now

                if self._debug_replan and self._debug_servo_count % 25 == 0:
                    if self._debug_last_interp is not None:
                        dpos = math.sqrt(
                            (interp_pose[0] - self._debug_last_interp[0]) ** 2 +
                            (interp_pose[1] - self._debug_last_interp[1]) ** 2 +
                            (interp_pose[2] - self._debug_last_interp[2]) ** 2)
                        self.get_logger().info(
                            f'[servo] c#{self._debug_servo_count}  '
                            f'interp=({interp_pose[0]:.4f},{interp_pose[1]:.4f},{interp_pose[2]:.4f})  '
                            f'Δ={dpos*1000:.1f}mm  tstart={t_start}')
                    self._debug_last_interp = list(interp_pose)
            except Exception as e:
                self.get_logger().warning(f"servoL failed: {e}")
                time.sleep(0.1)

    # ── Joint-mode helpers ───────────────────────────────────

    def _init_joint_ruckig_with_current(self):
        """Caller MUST hold _joint_ruckig_lock."""
        q = self._session.get_actual_q()
        if q is None:
            return False
        try:
            self._joint_ruckig.set_initial(list(q[:6]))
            self.get_logger().info(
                f"JointRuckig initialized at q=({q[0]:.3f},{q[1]:.3f},{q[2]:.3f},"
                f"{q[3]:.3f},{q[4]:.3f},{q[5]:.3f})")
            return True
        except Exception as e:
            self.get_logger().warning(f"Failed to init JointRuckig: {e}")
        return False

    def _servo_joint_loop(self):
        """One iteration of the joint-mode servo loop.

        Consumes a pending Cartesian target, runs RTDE IK via session,
        feeds JointRuckig, then dispatches a ``servoJ`` command.
        """
        # ① Consume pending Cartesian target ────────────────────────
        cart_target = None
        with self._pending_target_lock:
            if self._pending_cart_target is not None:
                cart_target = list(self._pending_cart_target)
                self._pending_cart_target = None  # consumed

        if cart_target is not None:
            # IK dedup: skip if target unchanged from last solve (< 0.5mm).
            # This avoids resetting the JointRuckig trajectory on every
            # planner tick, which would re-introduce the jerk-limited
            # ramp-up on each cycle — the primary cause of sluggishness.
            if self._last_ik_cart_target is not None:
                cart_delta = math.sqrt(
                    sum((cart_target[i] - self._last_ik_cart_target[i]) ** 2
                        for i in range(3)))
                if cart_delta < 0.0005:  # 0.5 mm deadband
                    # Target unchanged → keep JointRuckig running, skip IK
                    self._last_servo_cart_target = list(cart_target)
                    cart_target = None  # fall through to step ②

            if cart_target is not None:
                self._last_ik_cart_target = list(cart_target)
                try:
                    sess = self._session
                    if not sess.connected:
                        self.get_logger().warning("joint mode: session not connected")
                        time.sleep(0.01)
                        return

                    q_now = sess.get_actual_q()
                    if q_now is None:
                        self.get_logger().warning("joint mode: cannot get current q for IK")
                        time.sleep(0.01)
                        return

                    ik_start = time.perf_counter()
                    ik_start_mono = time.monotonic()
                    q_target = sess.solve_ik(
                        cart_target, list(q_now[:6]), self._ik_max_error)
                    ik_ms = (time.perf_counter() - ik_start) * 1000.0

                    if q_target is None:
                        self._ik_consecutive_fails += 1
                        self.get_logger().warning(
                            f"IK returned no solution (#{self._ik_consecutive_fails})")
                        if self._ik_consecutive_fails >= 10:
                            self.get_logger().error("IK failed 10× consecutively — stopping")
                            self._servo_running = False
                        return

                    # Jump rejection — only for similar targets (≤ 50mm apart).
                    if self._last_ik_joints is not None:
                        if self._last_servo_cart_target is not None:
                            cart_delta_jump = math.sqrt(sum(
                                (cart_target[i] - self._last_servo_cart_target[i]) ** 2
                                for i in range(3)))
                        else:
                            cart_delta_jump = 999.0
                        if cart_delta_jump > 0.05:
                            self._last_ik_joints = None  # new target, allow big jump
                        else:
                            jump = math.sqrt(sum(
                                (q_target[i] - self._last_ik_joints[i]) ** 2
                                for i in range(6)))
                            if jump > self._ik_jump_reject:
                                self.get_logger().warning(
                                    f"IK solution jump {jump:.2f} rad > threshold "
                                    f"{self._ik_jump_reject} rad — rejected")
                                return
                    self._last_servo_cart_target = list(cart_target)
                    self._last_ik_joints = q_target

                    # Feed JointRuckig
                    with self._joint_ruckig_lock:
                        if not self._joint_ruckig.initialized:
                            self._init_joint_ruckig_with_current()
                        if self._joint_ruckig.initialized:
                            self._joint_ruckig.set_target(q_target)
                            self._ik_consecutive_fails = 0

                    with self._servo_target_lock:
                        self._servo_target = q_target

                    if self._debug_replan:
                        timing_str = ''
                        if self._debug_timing and self._debug_cb_time > 0:
                            cb_to_ik_ms = (ik_start_mono - self._debug_cb_time) * 1000.0
                            timing_str = f'  CB→IK={cb_to_ik_ms:.1f}ms'
                            self._debug_cb_time = 0.0  # 消费后清零
                        self.get_logger().info(
                            f'[joint-ik] {ik_ms:.1f}ms  '
                            f'q=({q_target[0]:.2f},{q_target[1]:.2f},{q_target[2]:.2f},'
                            f'{q_target[3]:.2f},{q_target[4]:.2f},{q_target[5]:.2f}){timing_str}')
                except Exception as e:
                    self._ik_consecutive_fails += 1
                    self.get_logger().warning(f"IK exception: {e}")
                    if self._ik_consecutive_fails >= 10:
                        self._servo_running = False
                    time.sleep(0.01)
                    return

        # ② Step JointRuckig → servoJ ──────────────────────────────
        with self._joint_ruckig_lock:
            if self._joint_ruckig is not None and self._joint_ruckig.initialized:
                interp_q = self._joint_ruckig.step()
            else:
                interp_q = None

        if interp_q is None:
            with self._servo_target_lock:
                interp_q = list(self._servo_target) if self._servo_target is not None else None

        if interp_q is None:
            time.sleep(0.01)
            return

        t_servo_start = time.monotonic()
        try:
            sess = self._session
            t_start = sess.begin_servo_cycle()
            ok = sess.servo_j(interp_q, self._servo_speed, self._accel,
                              self._servo_time, self._servol_lookahead,
                              self._servol_gain)
            sess.end_servo_cycle(t_start)

            self._track_count += 1
            self._debug_servo_count += 1
            now = time.monotonic()
            if self._debug_servo and now - self._track_last_log > 1.0:
                timing_str = ''
                if self._debug_timing and self._debug_cb_time > 0:
                    cb_to_servo_ms = (t_servo_start - self._debug_cb_time) * 1000.0
                    timing_str = f'  CB→servoJ={cb_to_servo_ms:.1f}ms'
                    self._debug_cb_time = 0.0  # 消费后清零, 避免累计
                self.get_logger().info(
                    f"servoJ #{self._track_count} ok={ok}: "
                    f"q=({interp_q[0]:.3f},{interp_q[1]:.3f},{interp_q[2]:.3f},"
                    f"{interp_q[3]:.3f},{interp_q[4]:.3f},{interp_q[5]:.3f}){timing_str}")
                self._track_last_log = now

            if self._debug_servo and self._debug_servo_count % 25 == 0:
                if self._debug_last_interp is not None:
                    djoint = math.sqrt(sum(
                        (interp_q[i] - self._debug_last_interp[i]) ** 2
                        for i in range(6)))
                    self.get_logger().info(
                        f'[servoJ] c#{self._debug_servo_count}  '
                        f'q=({interp_q[0]:.2f},{interp_q[1]:.2f},{interp_q[2]:.2f},'
                        f'{interp_q[3]:.2f},{interp_q[4]:.2f},{interp_q[5]:.2f})  '
                        f'Δ={djoint:.3f}rad  tstart={t_start}')
                self._debug_last_interp = list(interp_q)
        except Exception as e:
            self.get_logger().warning(f"servoJ failed: {e}")
            time.sleep(0.1)

    def destroy_node(self):
        self._servo_thread_stop.set()
        self._servo_running = False
        if self._servo_thread_obj and self._servo_thread_obj.is_alive():
            self._servo_thread_obj.join(timeout=2.0)
        self._session.disconnect()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = URRTDEControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
