#!/usr/bin/env python3
"""
PiperControlNode: /execute_pose ActionServer + /gripper subscriber

Replaces ruckig_pkg (UR) as the motion backend.  Controls the Piper arm
via piper_sdk CAN interface.  No changes needed in action_executor_pkg.
"""

import math
import time
import traceback

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.action import ActionServer, CancelResponse, GoalResponse

from std_msgs.msg import Bool
from std_srvs.srv import Trigger
from sensor_msgs.msg import JointState
from geometry_msgs.msg import PoseStamped, TransformStamped
from tf2_ros import TransformBroadcaster

from baige_interfaces.action import ExecutePose

from piper_sdk import C_PiperInterface_V2


# ── Unit conversion constants ──────────────────────────────────────────────
M_TO_MM1000   = 1_000_000      # 1 m = 1_000_000 * 0.001 mm
RAD_TO_MDEG   = 180_000 / math.pi   # 1 rad = (180/π*1000) millidegrees
MM1000_TO_M   = 1 / M_TO_MM1000
MDEG_TO_RAD   = 1 / RAD_TO_MDEG

# Default joint names (match existing synapath convention)
JOINT_NAMES = [
    'joint1', 'joint2', 'joint3',
    'joint4', 'joint5', 'joint6',
    'gripper',
]


class PiperControlNode(Node):
    """Provides /execute_pose action server backed by Piper arm."""

    def __init__(self):
        super().__init__('piper_control_node')

        # ── Parameters ────────────────────────────────────────────────
        self.declare_parameter('can_port', 'can0')
        self.declare_parameter('auto_enable', True)
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('ee_frame', 'right_arm_flange_link')
        self.declare_parameter('move_speed_rate', 50)
        self.declare_parameter('move_mode', 0)        # 0=MOVE_P, 1=MOVE_J, 2=MOVE_L
        self.declare_parameter('pose_tolerance_xy', 0.01)
        self.declare_parameter('pose_tolerance_z', 0.01)
        self.declare_parameter('pose_tolerance_rpy', 0.05)
        self.declare_parameter('pose_timeout', 10.0)
        self.declare_parameter('pose_poll_interval', 0.05)
        self.declare_parameter('gripper_open_pos', 0.05)    # metres
        self.declare_parameter('gripper_close_pos', 0.01)   # metres
        self.declare_parameter('gripper_effort', 1.0)       # N/m

        can_port     = self.get_parameter('can_port').value
        self._auto_enable        = self.get_parameter('auto_enable').value
        self._base_frame         = self.get_parameter('base_frame').value
        self._ee_frame           = self.get_parameter('ee_frame').value
        self._speed_rate         = self.get_parameter('move_speed_rate').value
        self._move_mode          = self.get_parameter('move_mode').value
        self._tolerance_xy       = self.get_parameter('pose_tolerance_xy').value
        self._tolerance_z        = self.get_parameter('pose_tolerance_z').value
        self._tolerance_rpy      = self.get_parameter('pose_tolerance_rpy').value
        self._pose_timeout       = self.get_parameter('pose_timeout').value
        self._pose_poll_interval = self.get_parameter('pose_poll_interval').value
        self._gripper_open       = self.get_parameter('gripper_open_pos').value
        self._gripper_close      = self.get_parameter('gripper_close_pos').value
        self._gripper_effort     = self.get_parameter('gripper_effort').value

        # ── Piper SDK init ────────────────────────────────────────────
        self._piper = C_PiperInterface_V2(can_name=can_port)
        self._piper.ConnectPort()
        self.get_logger().info(f'Piper CAN connected on {can_port}')

        # ── Enable & go home once ─────────────────────────────────────
        if self._auto_enable:
            self._enable_arm()
            self._go_home()

        # ── Action server: /execute_pose ──────────────────────────────
        self._cb_group = ReentrantCallbackGroup()
        self._action_server = ActionServer(
            self,
            ExecutePose,
            '/execute_pose',
            execute_callback=self._execute_pose_cb,
            goal_callback=self._goal_cb,
            cancel_callback=self._cancel_cb,
            callback_group=self._cb_group,
        )
        self.get_logger().info('/execute_pose ActionServer ready')

        # ── Home service: /go_home ────────────────────────────────────
        self._go_home_srv = self.create_service(
            Trigger, '/go_home', self._go_home_cb, callback_group=self._cb_group
        )
        self.get_logger().info('/go_home Service ready')

        # ── Gripper subscriber: /gripper (Bool) ───────────────────────
        self.create_subscription(Bool, '/gripper', self._gripper_cb, 10)

        # ── TF broadcaster ────────────────────────────────────────────
        self._tf_broadcaster = TransformBroadcaster(self)

        # ── State publishers (for diagnostics / monitoring) ───────────
        self._joint_state_pub = self.create_publisher(JointState, 'piper/joint_states', 10)
        self._end_pose_pub    = self.create_publisher(PoseStamped, 'piper/end_pose', 10)

        # ── Periodic state timer (20 Hz) ──────────────────────────────
        self.create_timer(0.05, self._publish_state)

        # ── Auto-recovery state ────────────────────────────────────────
        self._prev_ctrl_mode = None
        self._last_recovery_ts = 0.0
        self._recovery_cooldown = 2.0          # 每次恢复操作至少间隔 2s
        self._recovery_teach_checked = False   # 是否初次示教检测已完成

        self.get_logger().info('PiperControlNode started')

    # ──────────────────────────────────────────────────────────────────────
    #  Arm enable / disable
    # ──────────────────────────────────────────────────────────────────────

    def _enable_arm(self) -> bool:
        """Enable all 6 motors + gripper, set CAN control + position mode."""
        self.get_logger().info('Enabling arm …')

        # 先检查当前机械臂状态
        try:
            arm_status = self._piper.GetArmStatus().arm_status
            self.get_logger().info(
                f'Arm status before enable: ctrl_mode={arm_status.ctrl_mode}, '
                f'teach_status={arm_status.teach_status}, '
                f'err_code={arm_status.err_code}'
            )
        except Exception:
            self.get_logger().info('Could not read arm status before enable')

        for attempt in range(10):
            self._piper.EnableArm(7)
            time.sleep(0.5)
            status = self._piper.GetArmLowSpdInfoMsgs()
            enabled = all(
                getattr(status, f'motor_{i}').foc_status.driver_enable_status
                for i in range(1, 7)
            )
            if enabled:
                break
            self.get_logger().info(f'  Waiting for enable … ({attempt + 1}/10)')
        else:
            self.get_logger().error('Failed to enable arm after 10 attempts')
            return False

        # 检查当前 ctrl_mode，如果处于示教模式则先强制切到 CAN 控制
        arm_status = self._piper.GetArmStatus().arm_status
        self.get_logger().info(
            f'Arm status after enable: ctrl_mode={arm_status.ctrl_mode}, '
            f'teach_status={arm_status.teach_status}, '
            f'err_code={arm_status.err_code}'
        )

        # Convert err_code to int for comparison (Piper SDK may return various types)
        err_val = int(arm_status.err_code) if hasattr(arm_status.err_code, '__int__') else 0

        if err_val != 0:
            self.get_logger().warn(
                f'Arm has error code {arm_status.err_code}, attempting to clear...'
            )
            # MotionCtrl_1 with emergency_stop=1 can sometimes clear errors
            self._piper.MotionCtrl_1(emergency_stop=0, track_ctrl=1)

        # 强制设 ctrl_mode = 0x01 (CAN 控制)，发两次确保生效
        for _ in range(2):
            self._piper.MotionCtrl_2(
                ctrl_mode=0x01,
                move_mode=self._move_mode,
                move_spd_rate_ctrl=self._speed_rate,
            )
            time.sleep(0.1)

        # Enable gripper（先 0x02 disable 再 0x01 enable，参考实现的做法）
        self._piper.GripperCtrl(0, 1000, 0x02, 0)
        time.sleep(0.05)
        self._piper.GripperCtrl(0, 1000, 0x01, 0)

        self.get_logger().info('Arm enabled, mode set to CAN + position')
        return True

    def _disable_arm(self):
        self._piper.DisableArm(7)
        self._piper.GripperCtrl(0, 1000, 0x02, 0)

    # ──────────────────────────────────────────────────────────────────────
    #  Auto-recovery: detect teaching-mode exit → restore CAN control
    # ──────────────────────────────────────────────────────────────────────

    def _recover_from_teaching_exit(self):
        """如果之前是示教模式，现在退出示教了，自动切回 CAN 控制。

        正在示教中（ctrl_mode==0x02）不做任何事，只在刚退出的瞬间恢复。
        """
        arm_status = self._piper.GetArmStatus().arm_status
        now = time.monotonic()
        if now - self._last_recovery_ts < self._recovery_cooldown:
            self._prev_ctrl_mode = arm_status.ctrl_mode
            return

        # 刚退出示教：prev=示教, current≠示教
        if self._prev_ctrl_mode == 0x02 and arm_status.ctrl_mode != 0x02:
            self.get_logger().info(
                'Teaching mode exited (ctrl_mode -> '
                f'0x{arm_status.ctrl_mode:02X}), restoring CAN control'
            )
            self._piper.MotionCtrl_2(0x01, self._move_mode, self._speed_rate)
            self._last_recovery_ts = now

        self._prev_ctrl_mode = arm_status.ctrl_mode

    # ──────────────────────────────────────────────────────────────────────
    #  Action server callbacks
    # ──────────────────────────────────────────────────────────────────────

    @staticmethod
    def _goal_cb(goal_request):
        return GoalResponse.ACCEPT

    @staticmethod
    def _cancel_cb(goal_handle):
        return CancelResponse.REJECT   # no cancellation for now

    async def _execute_pose_cb(self, goal_handle):
        """Execute a single PoseStamped target on the Piper arm."""
        target: PoseStamped = goal_handle.request.target_pose
        result = ExecutePose.Result()

        self.get_logger().info(
            f'execute_pose target: ({target.pose.position.x:.3f}, '
            f'{target.pose.position.y:.3f}, {target.pose.position.z:.3f}) '
            f'frame={target.header.frame_id}'
        )

        # ── Convert ROS Pose → Piper SDK units ────────────────────────
        x  = round(target.pose.position.x * M_TO_MM1000)
        y  = round(target.pose.position.y * M_TO_MM1000)
        z  = round(target.pose.position.z * M_TO_MM1000)

        # Quaternion → Euler XYZ (radians) → millidegrees
        from scipy.spatial.transform import Rotation as R
        q = target.pose.orientation
        roll_rad, pitch_rad, yaw_rad = R.from_quat([q.x, q.y, q.z, q.w]).as_euler('xyz')
        rx = round(roll_rad  * RAD_TO_MDEG)
        ry = round(pitch_rad * RAD_TO_MDEG)
        rz = round(yaw_rad   * RAD_TO_MDEG)

        self.get_logger().info(
            f'SDK units: pos=({x}, {y}, {z})  rpy_mdeg=({rx}, {ry}, {rz})'
        )

        # ── Send command ──────────────────────────────────────────────
        self._piper.MotionCtrl_2(
            ctrl_mode=0x01,
            move_mode=self._move_mode,
            move_spd_rate_ctrl=self._speed_rate,
        )
        self._piper.EndPoseCtrl(x, y, z, rx, ry, rz)

        # ── Wait for motion complete ──────────────────────────────────
        # EndPoseCtrl 非阻塞，先等 motion_status 变 1（开始运动），
        # 再等变回 0（到达），避免旧缓存值误判。
        # 如果 3s 内 motion_status 保持 0，检查实际位置再判断。
        deadline = time.monotonic() + self._pose_timeout
        started = False
        arrived  = False
        settle_deadline = time.monotonic() + 3.0

        while time.monotonic() < deadline:
            if not goal_handle.is_active:
                self.get_logger().warn('Goal no longer active')
                result.success = False
                result.error_message = 'Goal cancelled or deactivated'
                return result

            arm_status = self._piper.GetArmStatus().arm_status
            if not started:
                if arm_status.motion_status == 1:
                    started = True
                    self.get_logger().info('Arm started moving')
                elif time.monotonic() > settle_deadline:
                    self.get_logger().info('Already at target position, no motion needed')
                    arrived = True
                    break
            else:
                if arm_status.motion_status == 0:
                    arrived = True
                    break

            time.sleep(self._pose_poll_interval)

        if arrived:
            self.get_logger().info('Motion completed')
            result.success = True
            result.error_message = ''
        else:
            self.get_logger().warn(f'Motion timeout after {self._pose_timeout}s')
            result.success = False
            result.error_message = f'Motion timeout ({self._pose_timeout}s)'
            # Optionally cancel the current trajectory
            self._piper.MotionCtrl_1(emergency_stop=0, track_ctrl=3)

        goal_handle.succeed()
        return result

    # ──────────────────────────────────────────────────────────────────────
    #  Gripper
    # ──────────────────────────────────────────────────────────────────────

    def _gripper_cb(self, msg: Bool):
        """
        Map Bool → Piper GripperCtrl.

          True  (close/grip) → move to *gripper_close_pos* (e.g. 0.01 m)
          False (open/release) → move to *gripper_open_pos*  (e.g. 0.05 m)
        """
        pos_m = self._gripper_close if msg.data else self._gripper_open
        angle_sdk = round(pos_m * M_TO_MM1000)          # m → 0.001 mm
        effort_sdk = round(self._gripper_effort * 1000)  # N/m → 0.001 N/m

        self.get_logger().info(
            f'Gripper: {"CLOSE" if msg.data else "OPEN"}  '
            f'angle={pos_m:.3f}m  ({angle_sdk} SDK)  '
            f'effort={self._gripper_effort:.2f}Nm'
        )
        self._piper.GripperCtrl(
            gripper_angle=angle_sdk,
            gripper_effort=effort_sdk,
            gripper_code=0x01,
            set_zero=0,
        )

    # ──────────────────────────────────────────────────────────────────────
    #  Go Home (all joints to 0)
    # ──────────────────────────────────────────────────────────────────────

    def _go_home(self, timeout=None) -> bool:
        """Move all arm joints + gripper to 0.  Returns True on success.

        Args:
            timeout: 超时秒数，默认 self._pose_timeout。shutdown 时传短超时避免阻塞。
        """
        tout = self._pose_timeout if timeout is None else timeout
        self.get_logger().info(f'Going home: all joints and gripper to 0  (timeout={tout}s)')

        # 保存当前 move_mode，临时切到 MOVE_J
        restore_mode = self._move_mode
        self._piper.MotionCtrl_2(
            ctrl_mode=0x01,
            move_mode=1,              # MOVE_J
            move_spd_rate_ctrl=self._speed_rate,
        )

        # Send all arm joints to 0 (unit: millidegrees)
        self._piper.JointCtrl(0, 0, 0, 0, 0, 0)

        # Send gripper to 0 (fully closed / zero position)
        self._piper.GripperCtrl(
            gripper_angle=0,
            gripper_effort=1000,
            gripper_code=0x01,
            set_zero=0,
        )

        # Wait for motion complete using motion_status polling
        deadline = time.monotonic() + tout
        started = False
        arrived = False
        settle_deadline = time.monotonic() + 3.0   # 3s 窗口等待 motion 启动（0.3s 太短，刚使能时臂来不及响应）

        while time.monotonic() < deadline:
            arm_status = self._piper.GetArmStatus().arm_status
            if not started:
                if arm_status.motion_status == 1:
                    started = True
                    self.get_logger().info('Arm started homing')
                elif time.monotonic() > settle_deadline:
                    # 3s 还没开始运动：检查实际关节位置确认是否真的已在 home
                    try:
                        js = self._piper.GetArmJointMsgs().joint_state
                        joint_positions = [js.joint_1, js.joint_2, js.joint_3,
                                           js.joint_4, js.joint_5, js.joint_6]
                        max_offset = max(abs(p) for p in joint_positions)
                        if max_offset < 100:  # 所有关节在 100 mdeg (0.1°) 以内 → 真在家
                            self.get_logger().info('Arm appears to already be at home')
                            arrived = True
                        else:
                            self.get_logger().warn(
                                f'Arm not moving after 3s, max joint offset={max_offset} mdeg. '
                                'Retrying JointCtrl...'
                            )
                            self._piper.JointCtrl(0, 0, 0, 0, 0, 0)
                            settle_deadline = time.monotonic() + 3.0  # 再等一轮
                    except Exception as e:
                        self.get_logger().warn(f'Cannot verify home position: {e}')
                        arrived = True  # fallback：不卡死
                    break
            else:
                if arm_status.motion_status == 0:
                    arrived = True
                    break
            time.sleep(self._pose_poll_interval)

        # 恢复用户配置的 move_mode
        self._piper.MotionCtrl_2(
            ctrl_mode=0x01,
            move_mode=restore_mode,
            move_spd_rate_ctrl=self._speed_rate,
        )

        if arrived:
            self.get_logger().info('Home motion completed')
        else:
            self.get_logger().warn(f'Home motion timeout after {tout}s')
            self._piper.MotionCtrl_1(emergency_stop=0, track_ctrl=3)

        return arrived

    def _go_home_cb(self, request, response):
        """Service callback: move all arm joints + gripper to 0."""
        success = self._go_home()
        response.success = success
        response.message = 'All joints returned to 0' if success else f'Home motion timeout ({self._pose_timeout}s)'
        return response

    # ──────────────────────────────────────────────────────────────────────
    #  State publishing (monitoring + TF)
    # ──────────────────────────────────────────────────────────────────────

    def _publish_state(self):
        """Publish joint states, end-effector pose, and TF."""
        if not self._piper.isOk():
            return

        # 监控示教退出，自动恢复 CAN 控制
        self._recover_from_teaching_exit()

        try:
            # ── End pose (for TF) ─────────────────────────────────────
            end_pose = self._piper.GetArmEndPoseMsgs().end_pose
            px = end_pose.X_axis * MM1000_TO_M
            py = end_pose.Y_axis * MM1000_TO_M
            pz = end_pose.Z_axis * MM1000_TO_M
            roll_rad  = math.radians(end_pose.RX_axis / 1000)
            pitch_rad = math.radians(end_pose.RY_axis / 1000)
            yaw_rad   = math.radians(end_pose.RZ_axis / 1000)

            from scipy.spatial.transform import Rotation as R
            q = R.from_euler('xyz', [roll_rad, pitch_rad, yaw_rad]).as_quat()

            # ── Publish end_pose_stamped ────────────────────────────
            ps = PoseStamped()
            ps.header.stamp = self.get_clock().now().to_msg()
            ps.header.frame_id = self._base_frame
            ps.pose.position.x = px
            ps.pose.position.y = py
            ps.pose.position.z = pz
            ps.pose.orientation.x = q[0]
            ps.pose.orientation.y = q[1]
            ps.pose.orientation.z = q[2]
            ps.pose.orientation.w = q[3]
            self._end_pose_pub.publish(ps)

            # ── Broadcast TF: base_link → right_arm_flange_link ────
            t = TransformStamped()
            t.header.stamp = ps.header.stamp
            t.header.frame_id = self._base_frame
            t.child_frame_id  = self._ee_frame
            t.transform.translation.x = px
            t.transform.translation.y = py
            t.transform.translation.z = pz
            t.transform.rotation.x = q[0]
            t.transform.rotation.y = q[1]
            t.transform.rotation.z = q[2]
            t.transform.rotation.w = q[3]
            self._tf_broadcaster.sendTransform(t)

            # ── Joint states ─────────────────────────────────────────
            js = self._piper.GetArmJointMsgs().joint_state
            joint_pos_rad = [
                (js.joint_1 / 1000) * 0.017444,
                (js.joint_2 / 1000) * 0.017444,
                (js.joint_3 / 1000) * 0.017444,
                (js.joint_4 / 1000) * 0.017444,
                (js.joint_5 / 1000) * 0.017444,
                (js.joint_6 / 1000) * 0.017444,
            ]

            gripper_fb = self._piper.GetArmGripperMsgs().gripper_state
            gripper_pos_m = gripper_fb.grippers_angle / 1_000_000

            js_msg = JointState()
            js_msg.header.stamp = self.get_clock().now().to_msg()
            js_msg.name = JOINT_NAMES
            js_msg.position = joint_pos_rad + [gripper_pos_m]
            self._joint_state_pub.publish(js_msg)

        except Exception:
            self.get_logger().error(
                f'State publish error:\n{traceback.format_exc()}'
            )

    # ──────────────────────────────────────────────────────────────────────
    #  Shutdown
    # ──────────────────────────────────────────────────────────────────────

    def destroy_node(self):
        self._go_home(timeout=3.0)   # 短超时，不阻塞 shutdown
        self._disable_arm()
        self._piper.DisconnectPort()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = PiperControlNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        executor.remove_node(node)
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
