#!/usr/bin/env python3
"""
UR5 RTDE Controller Node

通过 RTDE (TCP:30004, 500Hz) 直接控制 UR5:
- /arm_cmd Topic 订阅: mode="track" → servoL (实时流式跟踪, initPeriod/waitPeriod), mode="goto" → moveL
- /execute_pose Action Server (兼容旧接口)
- 发布 /ur_rtde_controller/joint_states 和 /ur_rtde_controller/tcp_pose 及 TF
"""

import math
import time
import threading

import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer, GoalResponse, CancelResponse
from rclpy.duration import Duration

from magpie_interfaces.action import ExecutePose
from magpie_interfaces.msg import ArmCmd
from sensor_msgs.msg import JointState
from geometry_msgs.msg import PoseStamped, TransformStamped
import tf2_ros

from .ruckig_interpolator import RuckigInterpolator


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

        self._ctrl = None
        self._recv = None
        self._ctrl_lock = threading.Lock()
        self._ruckig_lock = threading.Lock()

        self._connect_rtde()

        self._ruckig = RuckigInterpolator(
            control_period=1.0 / self._servo_rate,
            max_velocity=self.get_parameter("ruckig_max_velocity").value,
            max_acceleration=self.get_parameter("ruckig_max_acceleration").value,
            max_jerk=self.get_parameter("ruckig_max_jerk").value,
        )

        self._action_server = ActionServer(
            self, ExecutePose, "/execute_pose",
            execute_callback=self._execute_cb,
            goal_callback=self._goal_cb,
            cancel_callback=self._cancel_cb,
        )

        self._arm_cmd_sub = self.create_subscription(
            ArmCmd, "/arm_cmd", self._arm_cmd_cb, 10
        )
        self._track_count = 0
        self._track_last_log = 0.0
        self._debug_last_target = None
        self._debug_last_interp = None
        self._debug_servo_count = 0

        self._servo_target = None
        self._servo_target_lock = threading.Lock()
        self._servo_running = False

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
            f"accel={self._accel}m/s², timeout={self._timeout}s"
        )

    def _connect_rtde(self):
        with self._ctrl_lock:
            if self._ctrl is not None and self._ctrl.isConnected():
                self._ctrl.disconnect()

        try:
            import rtde_control
            import rtde_receive
        except ImportError as e:
            self.get_logger().fatal(f"ur-rtde not installed: {e}")
            raise

        for attempt in range(1, self._reconnect_attempts + 1):
            try:
                new_ctrl = rtde_control.RTDEControlInterface(self._robot_ip)
                new_recv = rtde_receive.RTDEReceiveInterface(self._robot_ip)
                if new_ctrl.isConnected():
                    with self._ctrl_lock:
                        self._ctrl = new_ctrl
                        self._recv = new_recv
                    self.get_logger().info(
                        f"RTDE connected to {self._robot_ip}"
                    )
                    return
            except Exception as e:
                self.get_logger().warn(
                    f"RTDE connect attempt {attempt}/{self._reconnect_attempts} "
                    f"failed: {e}"
                )
            if attempt < self._reconnect_attempts:
                time.sleep(self._reconnect_delay)

        self.get_logger().error(
            f"RTDE connection failed after {self._reconnect_attempts} attempts"
        )

    def _ensure_connected(self):
        connected = False
        with self._ctrl_lock:
            if self._ctrl is not None and self._ctrl.isConnected():
                connected = True
        
        if not connected:
            self._connect_rtde()
            with self._ctrl_lock:
                return self._ctrl is not None and self._ctrl.isConnected()
        return True

    def _init_ruckig_with_current_pose(self):
        with self._ctrl_lock:
            recv = self._recv
        if recv is None:
            return False
        try:
            tcp = recv.getActualTCPPose()
            if tcp is not None and len(tcp) >= 6:
                self._ruckig.set_initial(list(tcp[:6]))
                self._debug_last_interp = None
                self.get_logger().info(
                    f"Ruckig initialized at "
                    f"pos=({tcp[0]:.3f},{tcp[1]:.3f},{tcp[2]:.3f})")
                return True
        except Exception as e:
            self.get_logger().warn(f"Failed to init Ruckig: {e}")
        return False

    def _reset_controller_for_servo(self):
        """Reset controller state before starting RTDE real-time streaming."""
        with self._ctrl_lock:
            ctrl = self._ctrl
        if ctrl is None:
            return
        try:
            ctrl.stopL(self._accel)
        except Exception:
            pass
        try:
            ctrl.servoStop(self._accel)
        except Exception:
            pass

    def _publish_state(self):
        with self._ctrl_lock:
            recv = self._recv
        if recv is None:
            return
        try:
            tcp = recv.getActualTCPPose()
            q = recv.getActualQ()
        except Exception:
            return

        if tcp is not None and len(tcp) >= 6:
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

        if q is not None and len(q) >= 6:
            js = JointState()
            js.header.stamp = self.get_clock().now().to_msg()
            js.name = JOINT_NAMES
            js.position = [float(v) for v in q[:6]]
            self._js_pub.publish(js)

    def _goal_cb(self, _goal_request):
        return GoalResponse.ACCEPT

    def _cancel_cb(self, _goal_handle):
        return CancelResponse.ACCEPT

    def _arm_cmd_cb(self, msg: ArmCmd):
        if not self._ensure_connected():
            self.get_logger().warn("arm_cmd ignored: RTDE not connected")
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

        if msg.mode == "track":
            with self._ruckig_lock:
                if not self._ruckig.initialized:
                    self._reset_controller_for_servo()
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
            self._servo_running = False
            with self._ruckig_lock:
                self._ruckig._init = False
            with self._ctrl_lock:
                ctrl = self._ctrl
            if ctrl:
                try:
                    ctrl.servoStop(self._accel)
                except Exception:
                    pass
        elif msg.mode == "goto":
            was_tracking = self._servo_running
            self._servo_running = False
            with self._ruckig_lock:
                self._ruckig._init = False
            with self._ctrl_lock:
                ctrl = self._ctrl
            if ctrl:
                try:
                    if was_tracking:
                        ctrl.servoStop(self._accel)
                    ctrl.moveL(target_vec, self._speed, self._accel, asynchronous=True)
                    self.get_logger().info(
                        f"goto: pos=({target_vec[0]:.3f},{target_vec[1]:.3f},{target_vec[2]:.3f})")
                except Exception as e:
                    self.get_logger().error(f"moveL failed: {e}")
        else:
            self.get_logger().warn(f"Unknown arm_cmd mode: '{msg.mode}'")

    def _servo_thread(self):
        while not self._servo_thread_stop.is_set():
            if not self._servo_running:
                time.sleep(0.01)
                continue

            if not self._ensure_connected():
                time.sleep(0.1)
                continue

            with self._ctrl_lock:
                ctrl = self._ctrl
            if ctrl is None:
                time.sleep(0.1)
                continue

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
                t_start = ctrl.initPeriod()
                ok = ctrl.servoL(interp_pose, self._servo_speed, self._accel, self._servo_time,
                                 self._servol_lookahead, self._servol_gain)
                ctrl.waitPeriod(t_start)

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
                self.get_logger().warn(f"servoL failed: {e}")
                time.sleep(0.1)

    def _execute_cb(self, goal_handle):
        request = goal_handle.request
        target = request.target_pose
        result = ExecutePose.Result()

        if not self._ensure_connected():
            result.success = False
            result.error_message = "RTDE not connected"
            self.get_logger().error(result.error_message)
            goal_handle.abort()
            return result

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
            aa[0],
            aa[1],
            aa[2],
        ]

        self.get_logger().info(
            f"moveL target: pos=({target_vec[0]:.3f},{target_vec[1]:.3f},{target_vec[2]:.3f}) "
            f"aa=({math.degrees(target_vec[3]):.1f}°,{math.degrees(target_vec[4]):.1f}°,{math.degrees(target_vec[5]):.1f}°)"
        )

        with self._ctrl_lock:
            ctrl = self._ctrl
        try:
            ctrl.moveL(target_vec, self._speed, self._accel, asynchronous=True)
        except Exception as e:
            result.success = False
            result.error_message = f"moveL failed: {e}"
            self.get_logger().error(result.error_message)
            goal_handle.abort()
            return result

        steady_count = 0
        deadline = time.monotonic() + self._timeout

        while time.monotonic() < deadline:
            if goal_handle.is_cancel_requested:
                with self._ctrl_lock:
                    ctrl = self._ctrl
                ctrl.stopL(self._accel)
                result.success = False
                result.error_message = "Cancelled"
                self.get_logger().info("moveL cancelled via stopL")
                goal_handle.canceled()
                return result

            if not self._ensure_connected():
                result.success = False
                result.error_message = "RTDE connection lost during motion"
                self.get_logger().error(result.error_message)
                goal_handle.abort()
                return result

            with self._ctrl_lock:
                ctrl = self._ctrl
            steady = ctrl.isSteady()
            if steady:
                steady_count += 1
                if steady_count >= 5:
                    result.success = True
                    self.get_logger().info("moveL completed")
                    goal_handle.succeed()
                    return result
            else:
                steady_count = 0

            with self._ctrl_lock:
                recv = self._recv
            try:
                tcp = recv.getActualTCPPose()
            except Exception:
                tcp = None

            if tcp is not None and len(tcp) >= 6:
                fb = ExecutePose.Feedback()
                fb.current_pose.header.frame_id = self._frame_id
                fb.current_pose.header.stamp = self.get_clock().now().to_msg()
                fb.current_pose.pose.position.x = float(tcp[0])
                fb.current_pose.pose.position.y = float(tcp[1])
                fb.current_pose.pose.position.z = float(tcp[2])

                aa_norm = math.sqrt(
                    tcp[3] * tcp[3] + tcp[4] * tcp[4] + tcp[5] * tcp[5]
                )
                if aa_norm < 1e-10:
                    fb.current_pose.pose.orientation.w = 1.0
                else:
                    half = aa_norm * 0.5
                    s = math.sin(half) / aa_norm
                    fb.current_pose.pose.orientation.w = math.cos(half)
                    fb.current_pose.pose.orientation.x = float(tcp[3]) * s
                    fb.current_pose.pose.orientation.y = float(tcp[4]) * s
                    fb.current_pose.pose.orientation.z = float(tcp[5]) * s

                dx = target_vec[0] - float(tcp[0])
                dy = target_vec[1] - float(tcp[1])
                dz = target_vec[2] - float(tcp[2])
                dist = math.sqrt(dx * dx + dy * dy + dz * dz)
                fb.progress = max(0.0, 1.0 - dist)
                fb.time_remaining = float(max(0.0, deadline - time.monotonic()))
                goal_handle.publish_feedback(fb)

            time.sleep(0.05)

        with self._ctrl_lock:
            ctrl = self._ctrl
        ctrl.stopL(self._accel)
        result.success = False
        result.error_message = f"Timeout after {self._timeout}s"
        self.get_logger().error(result.error_message)
        goal_handle.abort()
        return result

    def destroy_node(self):
        self._servo_thread_stop.set()
        self._servo_running = False
        if self._servo_thread_obj and self._servo_thread_obj.is_alive():
            self._servo_thread_obj.join(timeout=2.0)
        with self._ctrl_lock:
            if self._ctrl is not None:
                try:
                    self._ctrl.servoStop(self._accel)
                except Exception:
                    pass
                try:
                    self._ctrl.disconnect()
                except Exception:
                    pass
            if self._recv is not None:
                try:
                    self._recv.disconnect()
                except Exception:
                    pass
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
