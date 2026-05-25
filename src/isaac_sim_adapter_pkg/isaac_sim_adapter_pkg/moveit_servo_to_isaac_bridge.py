#!/usr/bin/env python3
"""
MoveIt Servo 到 Isaac Sim 桥接节点

功能：
1. 订阅 moveit_servo 的输出（通过 ros2_control 控制器或直接话题）
2. 转换为 JointState 并发布到 /joint_command（控制 Isaac Sim）
3. 订阅 /joint_states（从 Isaac Sim）并转发给需要的组件
4. 可选：发布 TF 树（从关节状态计算）

架构：
  ruckig_pkg → moveit_servo → ros2_control → 本节点 → Isaac Sim
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from rclpy.duration import Duration
import threading
import time


class MoveItServoToIsaacBridge(Node):
    """MoveIt Servo 到 Isaac Sim 桥接节点"""

    def __init__(self):
        super().__init__('moveit_servo_to_isaac_bridge')

        # 参数
        self.declare_parameter('joint_names', [])
        self.declare_parameter('controller_command_topic', '/joint_trajectory_controller/joint_trajectory')
        self.declare_parameter('control_mode', 'position')  # 'position', 'velocity', 'both'
        self.declare_parameter('publish_rate', 100.0)  # Hz
        self.declare_parameter('use_trajectory_interpolation', True)  # 是否插值轨迹点

        self.joint_names = self.get_parameter('joint_names').value
        self.controller_topic = self.get_parameter('controller_command_topic').value
        self.control_mode = self.get_parameter('control_mode').value
        self.publish_rate = self.get_parameter('publish_rate').value
        self.use_interpolation = self.get_parameter('use_trajectory_interpolation').value

        if not self.joint_names:
            self.get_logger().warn(
                'joint_names 参数为空，将从话题消息中自动检测'
            )

        # QoS 配置
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )

        # 订阅 moveit_servo 的输出（通过 ros2_control 控制器）
        # 通常是 JointTrajectory 消息
        self.trajectory_sub = self.create_subscription(
            JointTrajectory,
            self.controller_topic,
            self.trajectory_callback,
            qos_profile
        )

        # 发布到 Isaac Sim 的 /joint_command
        self.isaac_command_pub = self.create_publisher(
            JointState,
            '/joint_command',
            qos_profile
        )

        # 订阅 Isaac Sim 的 /joint_states（用于反馈和 TF 计算）
        self.isaac_states_sub = self.create_subscription(
            JointState,
            '/joint_states',
            self.isaac_states_callback,
            qos_profile
        )

        # 发布到标准 /joint_states（供其他节点使用，如 moveit_servo 反馈）
        self.ros2_joint_states_pub = self.create_publisher(
            JointState,
            '/joint_states',
            qos_profile
        )

        # 内部状态
        self.latest_trajectory = None
        self.trajectory_start_time = None
        self.current_trajectory_points = []
        self.trajectory_lock = threading.Lock()
        self.latest_isaac_state = None
        self.joint_names_detected = False

        # 定时器：定期发布命令到 Isaac Sim
        if self.publish_rate > 0:
            timer_period = 1.0 / self.publish_rate
            self.command_timer = self.create_timer(
                timer_period,
                self.publish_command_callback
            )
        else:
            self.command_timer = None

        self.get_logger().info(
            f'MoveIt Servo 到 Isaac Sim 桥接节点已启动\n'
            f'  控制器话题: {self.controller_topic}\n'
            f'  控制模式: {self.control_mode}\n'
            f'  发布频率: {self.publish_rate} Hz\n'
            f'  轨迹插值: {self.use_interpolation}\n'
            f'  关节名称: {self.joint_names if self.joint_names else "待检测"}'
        )

    def trajectory_callback(self, msg: JointTrajectory):
        """处理来自 moveit_servo/ros2_control 的轨迹命令"""
        if not msg.joint_names:
            self.get_logger().warn('收到空关节名称的轨迹消息')
            return

        # 自动检测关节名称
        if not self.joint_names_detected and msg.joint_names:
            self.joint_names = list(msg.joint_names)
            self.joint_names_detected = True
            self.get_logger().info(
                f'自动检测到关节名称: {self.joint_names}'
            )

        # 验证关节名称匹配
        if self.joint_names and msg.joint_names != self.joint_names:
            self.get_logger().warn(
                f'关节名称不匹配: 期望 {self.joint_names}, 收到 {msg.joint_names}'
            )

        with self.trajectory_lock:
            self.latest_trajectory = msg
            self.trajectory_start_time = self.get_clock().now()
            
            if self.use_interpolation and len(msg.points) > 1:
                # 存储轨迹点用于插值
                self.current_trajectory_points = list(msg.points)
            elif len(msg.points) > 0:
                # 只使用最后一个点
                self.current_trajectory_points = [msg.points[-1]]
            else:
                self.current_trajectory_points = []

        self.get_logger().info(
            f'收到新轨迹: {len(msg.points)} 个点, '
            f'关节: {msg.joint_names[:3]}...'
        )

    def isaac_states_callback(self, msg: JointState):
        """处理来自 Isaac Sim 的关节状态"""
        self.latest_isaac_state = msg

        # 自动检测关节名称
        if not self.joint_names_detected and msg.name:
            self.joint_names = list(msg.name)
            self.joint_names_detected = True
            self.get_logger().info(
                f'从 /joint_states 自动检测到关节名称: {self.joint_names}'
            )

        # 转发到标准 /joint_states（供 moveit_servo 等使用）
        self.ros2_joint_states_pub.publish(msg)

    def publish_command_callback(self):
        """定时发布命令到 Isaac Sim"""
        with self.trajectory_lock:
            if not self.current_trajectory_points:
                # 没有轨迹，发布零速度或保持当前位置
                if self.latest_isaac_state:
                    self._publish_zero_velocity_command()
                return

            # 计算当前时间在轨迹中的位置
            if self.trajectory_start_time is None:
                return

            elapsed = (self.get_clock().now() - self.trajectory_start_time).nanoseconds / 1e9

            # 获取当前应该执行的轨迹点
            current_point = self._get_current_trajectory_point(elapsed)

            if current_point is None:
                # 轨迹已完成，发布零速度
                self._publish_zero_velocity_command()
                return

            # 创建命令消息
            cmd_msg = JointState()
            cmd_msg.header.stamp = self.get_clock().now().to_msg()
            cmd_msg.name = self.joint_names

            if self.control_mode == 'position':
                cmd_msg.position = list(current_point.positions)
            elif self.control_mode == 'velocity':
                cmd_msg.velocity = list(current_point.velocities) if current_point.velocities else [0.0] * len(self.joint_names)
            elif self.control_mode == 'both':
                cmd_msg.position = list(current_point.positions)
                if current_point.velocities:
                    cmd_msg.velocity = list(current_point.velocities)
                else:
                    cmd_msg.velocity = [0.0] * len(self.joint_names)

            self.isaac_command_pub.publish(cmd_msg)

    def _get_current_trajectory_point(self, elapsed_time: float) -> JointTrajectoryPoint:
        """获取当前时间对应的轨迹点"""
        if not self.current_trajectory_points:
            return None

        # 如果只有一个点，直接返回
        if len(self.current_trajectory_points) == 1:
            point = self.current_trajectory_points[0]
            point_time = point.time_from_start.sec + point.time_from_start.nanosec / 1e9
            if elapsed_time >= point_time:
                return point
            return None

        # 找到当前时间对应的点
        for i, point in enumerate(self.current_trajectory_points):
            point_time = point.time_from_start.sec + point.time_from_start.nanosec / 1e9
            
            if elapsed_time <= point_time:
                if i == 0:
                    return point
                
                # 线性插值
                prev_point = self.current_trajectory_points[i - 1]
                prev_time = prev_point.time_from_start.sec + prev_point.time_from_start.nanosec / 1e9
                
                if point_time - prev_time < 1e-6:
                    return point
                
                # 插值因子
                alpha = (elapsed_time - prev_time) / (point_time - prev_time)
                
                # 创建插值点
                interp_point = JointTrajectoryPoint()
                interp_point.positions = [
                    prev_point.positions[j] + alpha * (point.positions[j] - prev_point.positions[j])
                    for j in range(len(point.positions))
                ]
                
                if prev_point.velocities and point.velocities:
                    interp_point.velocities = [
                        prev_point.velocities[j] + alpha * (point.velocities[j] - prev_point.velocities[j])
                        for j in range(len(point.velocities))
                    ]
                
                return interp_point

        # 超过最后一个点的时间，返回最后一个点
        return self.current_trajectory_points[-1]

    def _publish_zero_velocity_command(self):
        """发布零速度命令（保持当前位置）"""
        if self.latest_isaac_state is None:
            return

        cmd_msg = JointState()
        cmd_msg.header.stamp = self.get_clock().now().to_msg()
        cmd_msg.name = list(self.latest_isaac_state.name)
        cmd_msg.position = list(self.latest_isaac_state.position)
        cmd_msg.velocity = [0.0] * len(cmd_msg.name)

        self.isaac_command_pub.publish(cmd_msg)


def main(args=None):
    rclpy.init(args=args)
    node = MoveItServoToIsaacBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
