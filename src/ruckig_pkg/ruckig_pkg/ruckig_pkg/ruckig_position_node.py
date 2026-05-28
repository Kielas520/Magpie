#!/usr/bin/env python3
import csv
import datetime
import os
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from rclpy.duration import Duration
from geometry_msgs.msg import PoseStamped, TwistStamped, Pose
from nav_msgs.msg import Path
from std_msgs.msg import Header
import numpy as np
from scipy.spatial.transform import Rotation
import tf2_ros
from tf2_ros import TransformException
import queue
from collections import deque
import threading

from ruckig_pkg.ruckig_position_planner import RuckigPositionPlanner


class RuckigPositionTrajectoryNode(Node):
    """仅对末端笛卡尔位置 (x, y, z) 做 Ruckig 规划的节点"""

    def __init__(self):
        super().__init__('ruckig_position_node')

        # 1. 参数
        self._init_parameters()

        # 2. 变量和队列
        self._init_variables()

        # 3. TF
        self.tf_buffer = tf2_ros.Buffer(cache_time=Duration(seconds=10.0))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # 4. 通信
        self._init_communications()

        # 5. 启动状态机（等待 TF）
        self.get_logger().info('位置 Ruckig 节点已创建，等待 TF 数据以初始化位姿...')
        self.startup_timer = self.create_timer(1.0, self._startup_check_callback)

        self.control_timer = None
        self.position_feedback_timer = None

    def _init_parameters(self):
        """参数声明与读取（仅对 3 个平移自由度）"""
        self.declare_parameter('control_cycle', 0.01)
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('ee_frame', 'tool0')
        self.declare_parameter('servo_frame_id', 'base_link')

        # 这里只需要 3 自由度的限制
        self.declare_parameter('max_velocity', [0.1, 0.1, 0.1])
        self.declare_parameter('max_acceleration', [0.08, 0.08, 0.08])
        self.declare_parameter('max_jerk', [0.02, 0.02, 0.02])

        self.declare_parameter('enable_position_feedback', True)
        self.declare_parameter('position_feedback_rate', 10.0)
        self.declare_parameter('velocity_scale_factor', 1.0)

        self.control_cycle = self.get_parameter('control_cycle').value
        self.base_frame = self.get_parameter('base_frame').value
        self.ee_frame = self.get_parameter('ee_frame').value
        self.servo_frame_id = self.get_parameter('servo_frame_id').value
        self.enable_position_feedback = self.get_parameter('enable_position_feedback').value
        self.position_feedback_rate = self.get_parameter('position_feedback_rate').value
        self.velocity_scale_factor = self.get_parameter('velocity_scale_factor').value

        if self.velocity_scale_factor != 1.0:
            self.get_logger().info(f'速度缩放因子已设置: {self.velocity_scale_factor:.4f}')

        # 仅 3 自由度
        self.dof = 3
        # 截取前三个分量，以防用户给了更长的数组
        self.max_velocity = np.array(self.get_parameter('max_velocity').value[:self.dof])
        self.max_acceleration = np.array(self.get_parameter('max_acceleration').value[:self.dof])
        self.max_jerk = np.array(self.get_parameter('max_jerk').value[:self.dof])

    def _init_variables(self):
        self.planner = None
        self.input_target_queue = queue.Queue()
        self.output_trajectory_queue = queue.Queue(maxsize=1000)

        self.path_history = deque(maxlen=2000)
        self.current_frame_id = self.base_frame

        # 当前姿态（仅用于构造完整 Pose），初始为单位四元数
        self.current_orientation = np.array([0.0, 0.0, 0.0, 1.0])

        # ========== ruckig 点保存到文件 ==========
        self._output_lock = threading.Lock()
        self._output_csv_path = None
        self._output_file = None
        self._output_writer = None
        self._trajectory_point_index = 0
        self._output_flush_every = 200  # 频繁 flush 会影响控制循环

    def _get_output_dir(self) -> str:
        # 当前文件在: .../ruckig_pkg/ruckig_pkg/ruckig_pkg/
        # scripts/output 在: .../ruckig_pkg/ruckig_pkg/scripts/output/
        pkg_root = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
        return os.path.join(pkg_root, "scripts", "output")

    def _restart_output_csv(self):
        """(重新)打开输出 CSV，并将时间戳从 0 开始。"""
        output_dir = self._get_output_dir()
        os.makedirs(output_dir, exist_ok=True)

        with self._output_lock:
            if self._output_file is not None:
                try:
                    self._output_file.close()
                except Exception:
                    pass

            if self._output_csv_path is None:
                ts = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
                self._output_csv_path = os.path.join(
                    output_dir, f"ruckig_points_{ts}.csv"
                )

            self._output_file = open(self._output_csv_path, "w", newline="")
            self._output_writer = csv.writer(self._output_file)
            self._output_writer.writerow(
                [
                    "t_sec",
                    "px",
                    "py",
                    "pz",
                    "vx",
                    "vy",
                    "vz",
                    "ax",
                    "ay",
                    "az",
                ]
            )
            self._trajectory_point_index = 0

    def _init_communications(self):
        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        # 输入仍然使用 PoseStamped，只取 position
        self.sub_target_pose = self.create_subscription(
            PoseStamped, 'target_ee_pose', self._target_pose_cb, qos
        )

        # 允许外部重置 Ruckig 起点（只取 position xyz）
        self.sub_reset_current_pose = self.create_subscription(
            PoseStamped, 'reset_current_ee_pose', self._reset_current_pose_cb, qos
        )

        # 输出：位置 & 速度
        self.pub_servo_cmd = self.create_publisher(
            TwistStamped, '/servo_node/delta_twist_cmds', qos
        )
        self.pub_next_pose = self.create_publisher(
            PoseStamped, 'next_ee_pose', qos
        )
        self.pub_viz_path = self.create_publisher(
            Path, 'interpolated_ee_trajectory_path', qos
        )

    # ================= 启动流程 =================

    def _startup_check_callback(self):
        """等待 TF，获取初始 xyz，并启动 Ruckig 线程与控制循环"""
        initial_pose_6d = self._get_tf_pose_6d()

        if initial_pose_6d is None:
            self.get_logger().warn(
                f'等待初始 TF ({self.base_frame} -> {self.ee_frame})...',
                throttle_duration_sec=2.0,
            )
            return

        # 记录当前姿态四元数（后续用于组合 Pose）
        pos = initial_pose_6d[:3]
        euler = initial_pose_6d[3:]
        self.current_orientation = Rotation.from_euler('xyz', euler).as_quat()

        self.get_logger().info(f'成功获取初始位置: {pos}')

        # 初始化 3D Ruckig Planner
        self.planner = RuckigPositionPlanner(
            control_period=self.control_cycle,
            max_velocity=self.max_velocity,
            max_acceleration=self.max_acceleration,
            max_jerk=self.max_jerk,
        )

        # 只把 xyz 传给 ruckig
        self.planner.set_initial_current(pos)

        # 打开输出文件（后续每个 ruckig 点都会落盘）
        self._restart_output_csv()

        # 不启用 finished 后的 TF 同步回环：只做纯插值迭代输出
        self.planner.start(
            self.input_target_queue,
            self.output_trajectory_queue,
            pose_callback=None,
        )

        self.destroy_timer(self.startup_timer)

        # 控制循环：每个 Ruckig 结果计算一次就发布一次
        self.control_timer = self.create_timer(
            self.control_cycle, self._control_loop_cb
        )

        if self.enable_position_feedback:
            self.position_feedback_timer = self.create_timer(
                1.0 / self.position_feedback_rate, self._feedback_update_cb
            )

        self.get_logger().info('位置 Ruckig 系统初始化完成，进入主控制循环。')

    # ================= 回调 =================

    def _target_pose_cb(self, msg: PoseStamped):
        """接收新的目标位姿，只提取 position (x,y,z)"""
        if self.planner is None:
            return

        target_pos = self._pose_to_position_array(msg.pose)
        if target_pos is None:
            return

        self.current_frame_id = msg.header.frame_id
        try:
            self.input_target_queue.put_nowait(target_pos)
            self.get_logger().info('收到新的 3D 位置目标点，已加入规划队列。')
        except queue.Full:
            self.get_logger().warn('输入队列已满，丢弃 3D 位置目标点。')

    def _reset_current_pose_cb(self, msg: PoseStamped):
        """重置 Ruckig 当前状态：将当前位置设为 msg.pose.position"""
        if self.planner is None:
            return

        pos = self._pose_to_position_array(msg.pose)
        if pos is None:
            return

        try:
            self.planner.set_initial_current(pos)
            # 清空输出队列，避免发布旧轨迹残留
            try:
                while True:
                    self.output_trajectory_queue.get_nowait()
            except queue.Empty:
                pass

            # 将时间戳从 0 重新开始，并清空旧轨迹文件内容
            self._restart_output_csv()

            self.get_logger().info(
                f'Ruckig 起点已重置为: ({pos[0]:.4f}, {pos[1]:.4f}, {pos[2]:.4f})'
            )
        except Exception as e:
            self.get_logger().error(f'重置 Ruckig 起点失败: {e}')

    def _control_loop_cb(self):
        """高频控制循环，仅处理 3 维位置与速度；计算一次，发布一次"""
        try:
            state = self.output_trajectory_queue.get_nowait()
        except queue.Empty:
            return

        pos_array_full = np.array(state['position'])
        vel_array_full = np.array(state['velocity'])
        acc_array_full = np.array(state.get('acceleration', [0.0, 0.0, 0.0]))

        # 只取前三个分量
        pos_xyz = pos_array_full[:3]
        vel_xyz = vel_array_full[:3]
        acc_xyz = acc_array_full[:3]

        # 将当前 ruckig 点写入输出 CSV：t 从 0 递增
        with self._output_lock:
            if self._output_writer is not None and self._output_file is not None:
                t_sec = self._trajectory_point_index * self.control_cycle
                self._output_writer.writerow(
                    [
                        t_sec,
                        float(pos_xyz[0]),
                        float(pos_xyz[1]),
                        float(pos_xyz[2]),
                        # 这里保存的是 ruckig 规划器输出的原始速度（未做 velocity_scale_factor 缩放）
                        float(vel_xyz[0]),
                        float(vel_xyz[1]),
                        float(vel_xyz[2]),
                        float(acc_xyz[0]),
                        float(acc_xyz[1]),
                        float(acc_xyz[2]),
                    ]
                )
                self._trajectory_point_index += 1
                if (
                    self._trajectory_point_index % self._output_flush_every == 0
                ):
                    self._output_file.flush()

        # Pose 输出：位置使用 Ruckig 结果，姿态用当前 TF 姿态（只做复制，不规划）
        pose_msg = self._position_to_pose_stamped(
            pos_xyz, self.current_frame_id, self.current_orientation
        )
        self.pub_next_pose.publish(pose_msg)

        # Twist 输出：线速度用 ruckig，角速度全 0
        vel_xyz_scaled = vel_xyz * self.velocity_scale_factor
        twist_msg = self._array3_to_twist_stamped(
            vel_xyz_scaled, self.servo_frame_id
        )
        self.pub_servo_cmd.publish(twist_msg)

        # 可视化路径
        self._publish_path_viz(pose_msg)

    def _feedback_update_cb(self):
        """低频反馈：只用于更新当前姿态四元数（不改 ruckig 内部位置），便于发布 Pose"""
        pose_6d = self._get_tf_pose_6d()
        if pose_6d is None:
            return
        euler = pose_6d[3:]
        self.current_orientation = Rotation.from_euler('xyz', euler).as_quat()

    # ================= 工具函数 =================

    def _get_tf_pose_6d(self):
        """从 TF 获取 [x,y,z,rx,ry,rz]（用于初始化和姿态更新）"""
        try:
            t = self.tf_buffer.lookup_transform(
                self.base_frame, self.ee_frame, rclpy.time.Time()
            )
            pos = [
                t.transform.translation.x,
                t.transform.translation.y,
                t.transform.translation.z,
            ]
            quat = [
                t.transform.rotation.x,
                t.transform.rotation.y,
                t.transform.rotation.z,
                t.transform.rotation.w,
            ]
            euler = Rotation.from_quat(quat).as_euler('xyz', degrees=False)
            return np.concatenate([pos, euler])
        except TransformException:
            return None

    def _get_tf_position_3d(self):
        """仅返回当前 xyz 位置（给 ruckig 反馈使用）"""
        pose_6d = self._get_tf_pose_6d()
        if pose_6d is None:
            return None
        return np.array(pose_6d[:3])

    def _pose_to_position_array(self, pose: Pose):
        """Pose -> 仅取 [x,y,z]"""
        try:
            return np.array(
                [pose.position.x, pose.position.y, pose.position.z],
                dtype=float,
            )
        except ValueError as e:
            self.get_logger().error(f'位置提取失败: {e}')
            return None

    def _position_to_pose_stamped(self, pos_arr, frame_id, quat):
        """[x,y,z] + 四元数 -> PoseStamped"""
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = frame_id

        msg.pose.position.x = float(pos_arr[0])
        msg.pose.position.y = float(pos_arr[1])
        msg.pose.position.z = float(pos_arr[2])

        # 使用给定四元数（来自 TF）
        msg.pose.orientation.x = float(quat[0])
        msg.pose.orientation.y = float(quat[1])
        msg.pose.orientation.z = float(quat[2])
        msg.pose.orientation.w = float(quat[3])
        return msg

    def _array3_to_twist_stamped(self, vel_arr, frame_id):
        """[vx,vy,vz] -> TwistStamped（角速度为 0）"""
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = frame_id
        msg.twist.linear.x = float(vel_arr[0])
        msg.twist.linear.y = float(vel_arr[1])
        msg.twist.linear.z = float(vel_arr[2])
        msg.twist.angular.x = 0.0
        msg.twist.angular.y = 0.0
        msg.twist.angular.z = 0.0
        return msg

    def _publish_path_viz(self, new_pose_stamped: PoseStamped):
        self.path_history.append(new_pose_stamped)

        path_msg = Path()
        path_msg.header = new_pose_stamped.header
        path_msg.poses = list(self.path_history)

        self.pub_viz_path.publish(path_msg)

    def destroy_node(self):
        with self._output_lock:
            if self._output_file is not None:
                try:
                    self._output_file.flush()
                except Exception:
                    pass
                try:
                    self._output_file.close()
                except Exception:
                    pass
            self._output_file = None
            self._output_writer = None
        if self.planner:
            self.planner.end()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = RuckigPositionTrajectoryNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

