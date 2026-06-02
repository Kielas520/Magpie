#!/usr/bin/env python3
"""UR5 键盘控制 — 通过 /execute_pose Action 发送 Cartesian 目标。空格急停。"""

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import JointState
from baige_interfaces.action import ExecutePose
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from tf2_ros import Buffer, TransformListener
import math
import sys
import select
import termios
import tty
import os
import threading


JOINT_NAMES = [
    "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
    "wrist_1_joint", "wrist_2_joint", "wrist_3_joint",
]


class UR5KeyboardControlNode(Node):
    """键盘控制节点：读取 TF tool0 位姿，按键步进修改，发送 /execute_pose Action。
    空格 = 急停，取消当前运动并保持当前位置。"""

    def __init__(self):
        super().__init__('ur5_keyboard_control_node')

        self.declare_parameter('frame_id', 'base_link')
        self.declare_parameter('ee_frame', 'tool0')
        self.declare_parameter('linear_step', 0.01)
        self.declare_parameter('angular_step', 0.03)
        self.declare_parameter('action_timeout_sec', 10.0)

        self.frame_id = self.get_parameter('frame_id').value
        self.ee_frame = self.get_parameter('ee_frame').value
        self.linear_step = self.get_parameter('linear_step').value
        self.angular_step = self.get_parameter('angular_step').value
        self.action_timeout = self.get_parameter('action_timeout_sec').value

        self._cb_group = ReentrantCallbackGroup()

        # /execute_pose ActionClient
        self._action_client = ActionClient(
            self, ExecutePose, '/execute_pose',
            callback_group=self._cb_group,
        )

        # /scaled_joint_trajectory_controller ActionClient (急停用)
        self._stop_client = ActionClient(
            self, FollowJointTrajectory,
            '/scaled_joint_trajectory_controller/follow_joint_trajectory',
            callback_group=self._cb_group,
        )

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # 当前关节角度（急停用）
        self._joint_positions: dict[str, float] = {}
        self._joint_lock = threading.Lock()
        self.create_subscription(JointState, '/joint_states', self._js_cb, 10)

        self._pose = None
        self._pose_lock = threading.Lock()
        self._initialized = False
        self._active_goal = None

        self.create_timer(1.0, self._try_init)

    def _js_cb(self, msg: JointState):
        with self._joint_lock:
            for name, pos in zip(msg.name, msg.position):
                self._joint_positions[name] = float(pos)

    def _try_init(self):
        if self._initialized:
            return
        try:
            t = self.tf_buffer.lookup_transform(
                self.frame_id, self.ee_frame, rclpy.time.Time())
            with self._pose_lock:
                self._pose = t.transform
                self._initialized = True
            x = t.transform.translation.x
            y = t.transform.translation.y
            z = t.transform.translation.z
            self.get_logger().info(f'初始位姿: ({x:.3f}, {y:.3f}, {z:.3f})')
            self._print_help()
        except Exception:
            frames = []
            try:
                frames = self.tf_buffer.all_frames_as_string().split('\n')
            except Exception:
                pass
            tf_info = ' '.join(f.strip() for f in frames if f.strip())
            print(f'\r[等待 TF {self.frame_id}→{self.ee_frame} ...] {tf_info[:80]}',
                  end='', flush=True)

    def _print_help(self):
        print()
        print('===  UR5 键盘控制  ===')
        print('  W/S    前/后    (+X / -X)')
        print('  A/D    左/右    (+Y / -Y)')
        print('  Q/E    上/下    (+Z / -Z)')
        print('  U/O    偏航+/-  (Yaw)')
        print('  I/K    俯仰+/-  (Pitch)')
        print('  J/L    横滚+/-  (Roll)')
        print('  SPACE  急停 (取消运动, 保持当前位置)')
        print('  R      重读当前位姿')
        print('  H      帮助')
        print(f'  步长:  平移={self.linear_step:.3f}m  旋转={self.angular_step:.3f}rad')
        print('  Ctrl+C 退出')
        print()

    # ---- quaternion / euler ----

    @staticmethod
    def _quat_to_rpy(q):
        sinr = 2.0 * (q.w * q.x + q.y * q.z)
        cosr = 1.0 - 2.0 * (q.x * q.x + q.y * q.y)
        roll = math.atan2(sinr, cosr)
        sinp = 2.0 * (q.w * q.y - q.z * q.x)
        pitch = math.asin(max(-1.0, min(1.0, sinp)))
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(siny, cosy)
        return roll, pitch, yaw

    @staticmethod
    def _rpy_to_quat(roll, pitch, yaw):
        cr, sr = math.cos(roll / 2), math.sin(roll / 2)
        cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
        cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
        return (
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
            cr * cp * cy + sr * sp * sy,
        )

    # ---- emergency stop ----

    def _emergency_stop(self):
        """取消当前运动 + 直接向控制器发送保持当前位置指令。"""
        # 1. 取消 /execute_pose goal
        if self._active_goal is not None:
            self._active_goal.cancel_goal_async()
            self._active_goal = None
            self.get_logger().warn('EMERGENCY STOP: 已取消当前运动目标')

        # 2. 直接向控制器发 FollowJointTrajectory 保持当前位置
        if not self._stop_client.wait_for_server(timeout_sec=1.0):
            self.get_logger().error('无法连接 scaled_joint_trajectory_controller')
            return

        with self._joint_lock:
            try:
                current_q = [self._joint_positions[n] for n in JOINT_NAMES]
            except KeyError:
                self.get_logger().error('无法读取当前关节角度')
                return

        stop_goal = FollowJointTrajectory.Goal()
        stop_goal.trajectory.joint_names = JOINT_NAMES
        point = JointTrajectoryPoint()
        point.positions = [float(q) for q in current_q]
        point.velocities = [0.0] * 6
        point.time_from_start.sec = 0
        point.time_from_start.nanosec = 0
        stop_goal.trajectory.points = [point]

        self._stop_client.send_goal_async(stop_goal)
        self.get_logger().warn(
            f'EMERGENCY STOP: 保持当前位置 '
            f'{[f"{q:.3f}" for q in current_q]}'
        )
        print('\r[急停!] 保持当前位置                          ', flush=True)

    # ---- action ----

    def _send_goal(self, pose_msg):
        goal = ExecutePose.Goal()
        goal.target_pose = pose_msg
        send_future = self._action_client.send_goal_async(goal)

        def _done(fut):
            gh = fut.result() if fut.result() else None
            if gh and gh.accepted:
                self._active_goal = gh
            else:
                self.get_logger().warn('Goal rejected')

        send_future.add_done_callback(_done)

    # ---- keyboard ----

    def _handle_key(self, key):
        if not self._initialized:
            self.get_logger().info('尚未初始化，等待 TF...')
            return

        # 急停
        if key == ' ':
            self._emergency_stop()
            return

        with self._pose_lock:
            t = self._pose
            roll, pitch, yaw = self._quat_to_rpy(t.rotation)
            desc = ''

            if key == 'w':
                t.translation.x += self.linear_step; desc = '+X'
            elif key == 's':
                t.translation.x -= self.linear_step; desc = '-X'
            elif key == 'a':
                t.translation.y += self.linear_step; desc = '+Y'
            elif key == 'd':
                t.translation.y -= self.linear_step; desc = '-Y'
            elif key == 'q':
                t.translation.z += self.linear_step; desc = '+Z'
            elif key == 'e':
                t.translation.z -= self.linear_step; desc = '-Z'
            elif key == 'u':
                yaw += self.angular_step; desc = '+Yaw'
            elif key == 'o':
                yaw -= self.angular_step; desc = '-Yaw'
            elif key == 'i':
                pitch += self.angular_step; desc = '+Pitch'
            elif key == 'k':
                pitch -= self.angular_step; desc = '-Pitch'
            elif key == 'j':
                roll += self.angular_step; desc = '+Roll'
            elif key == 'l':
                roll -= self.angular_step; desc = '-Roll'
            elif key == 'r':
                self._initialized = False
                print('\r[重读位姿]', end='', flush=True)
                return
            elif key == 'h':
                self._print_help()
                return
            else:
                return

            qx, qy, qz, qw = self._rpy_to_quat(roll, pitch, yaw)
            t.rotation.x = qx
            t.rotation.y = qy
            t.rotation.z = qz
            t.rotation.w = qw

            msg = PoseStamped()
            msg.header.frame_id = self.frame_id
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.pose.position.x = float(t.translation.x)
            msg.pose.position.y = float(t.translation.y)
            msg.pose.position.z = float(t.translation.z)
            msg.pose.orientation.x = qx
            msg.pose.orientation.y = qy
            msg.pose.orientation.z = qz
            msg.pose.orientation.w = qw

            self._send_goal(msg)

            x, y, z = t.translation.x, t.translation.y, t.translation.z
            print(f'\r[{desc:>5s}]  '
                  f'x={x:+.3f} y={y:+.3f} z={z:+.3f}  '
                  f'R={roll:+5.2f} P={pitch:+5.2f} Y={yaw:+5.2f}  ',
                  end='', flush=True)

    def _run_kb_loop(self):
        fd = sys.stdin.fileno()
        old = termios.tcgetattr(fd)
        try:
            tty.setraw(fd)
            os.system('stty -echo')
            while rclpy.ok():
                if select.select([sys.stdin], [], [], 0.05)[0]:
                    ch = sys.stdin.read(1)
                    if ch == '\x03':
                        break
                    self._handle_key(ch)
        finally:
            os.system('stty echo')
            termios.tcsetattr(fd, termios.TCSADRAIN, old)

    def destroy_node(self):
        if self._active_goal:
            self._active_goal.cancel_goal_async()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    if not sys.stdin.isatty():
        print('需要终端 TTY，请用 ros2 run 启动', file=sys.stderr)
        sys.exit(1)
    node = UR5KeyboardControlNode()
    exe = rclpy.executors.MultiThreadedExecutor()
    exe.add_node(node)
    threading.Thread(target=node._run_kb_loop, daemon=True).start()
    try:
        exe.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
