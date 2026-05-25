#!/usr/bin/env python3
"""
Isaac Sim 桥接节点

功能：
1. 订阅 ros2_control 的关节状态（从硬件接口或控制器）
2. 发布到 Isaac Sim 的 /joint_command（控制机械臂）
3. 订阅 Isaac Sim 的 /joint_states（获取当前状态）
4. 发布到 ROS2 的 /joint_states（供 ros2_control 读取）

消息类型：sensor_msgs/JointState
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy


class IsaacSimBridgeNode(Node):
    """Isaac Sim 桥接节点：处理 JointState 消息的双向转换"""

    def __init__(self):
        super().__init__('isaac_sim_bridge_node')

        # 参数
        self.declare_parameter('joint_names', [])
        self.declare_parameter('control_mode', 'velocity')  # 'position', 'velocity', 'both'
        self.declare_parameter('publish_rate', 100.0)  # Hz

        self.joint_names = self.get_parameter('joint_names').value
        self.control_mode = self.get_parameter('control_mode').value
        self.publish_rate = self.get_parameter('publish_rate').value

        if not self.joint_names:
            self.get_logger().warn(
                'joint_names 参数为空，将从 /joint_states 自动检测'
            )

        # QoS 配置（与 Isaac Sim 匹配）
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )

        # 订阅 Isaac Sim 的 /joint_states（获取当前状态）
        self.isaac_joint_states_sub = self.create_subscription(
            JointState,
            '/joint_states',  # Isaac Sim 发布
            self._isaac_joint_states_callback,
            qos_profile
        )

        # 发布到 Isaac Sim 的 /joint_command（发送命令）
        self.isaac_joint_command_pub = self.create_publisher(
            JointState,
            '/joint_command',  # Isaac Sim 订阅
            qos_profile
        )

        # 订阅 ros2_control 的关节命令（从控制器）
        # 这可能是 joint_trajectory_controller 或其他控制器发布的话题
        self.declare_parameter('controller_command_topic', '/joint_trajectory_controller/joint_trajectory')
        controller_topic = self.get_parameter('controller_command_topic').value
        
        # 注意：这里我们可能需要订阅 trajectory_msgs/JointTrajectory
        # 但为了简化，我们先假设有节点将轨迹转换为 JointState
        # 或者我们可以订阅标准的 /joint_states（如果硬件接口发布命令）
        self.ros2_joint_command_sub = self.create_subscription(
            JointState,
            '/joint_states',  # 标准话题，可能是硬件接口发布的命令
            self._ros2_joint_command_callback,
            qos_profile
        )

        # 发布到 ROS2 的 /joint_states（供 ros2_control 硬件接口读取）
        # 这是从 Isaac Sim 接收的状态，转发给硬件接口
        self.ros2_joint_states_pub = self.create_publisher(
            JointState,
            '/joint_states',  # 标准话题，硬件接口会订阅
            qos_profile
        )

        # 内部状态
        self.latest_isaac_state = None
        self.latest_ros2_command = None
        self.joint_names_detected = False

        # 定时器：定期发布命令到 Isaac Sim
        if self.publish_rate > 0:
            timer_period = 1.0 / self.publish_rate
            self.command_timer = self.create_timer(
                timer_period,
                self._publish_command_callback
            )
        else:
            self.command_timer = None

        self.get_logger().info(
            f'Isaac Sim 桥接节点已启动\n'
            f'  控制模式: {self.control_mode}\n'
            f'  发布频率: {self.publish_rate} Hz\n'
            f'  关节名称: {self.joint_names if self.joint_names else "待检测"}'
        )

    def _isaac_joint_states_callback(self, msg: JointState):
        """处理来自 Isaac Sim 的关节状态"""
        self.latest_isaac_state = msg

        # 自动检测关节名称（如果未配置）
        if not self.joint_names_detected and msg.name:
            self.joint_names = list(msg.name)
            self.joint_names_detected = True
            self.get_logger().info(
                f'自动检测到关节名称: {self.joint_names}'
            )

        # 转发到 ROS2 标准 /joint_states（供 ros2_control 硬件接口读取）
        # 注意：这需要确保硬件接口订阅的是 /joint_states 而不是其他话题
        self.ros2_joint_states_pub.publish(msg)

    def _ros2_joint_command_callback(self, msg: JointState):
        """处理来自 ros2_control 的关节命令"""
        # 这可能是硬件接口发布的命令（从控制器接收）
        # 我们将其作为命令发送到 Isaac Sim
        self.latest_ros2_command = msg

    def _publish_command_callback(self):
        """定时发布命令到 Isaac Sim"""
        if self.latest_ros2_command is None:
            # 如果没有命令，发布零速度/当前位置
            if self.latest_isaac_state is not None:
                self._publish_zero_command()
            return

        # 创建命令消息
        cmd_msg = JointState()
        cmd_msg.header.stamp = self.get_clock().now().to_msg()
        cmd_msg.name = self.latest_ros2_command.name

        if self.control_mode == 'position':
            cmd_msg.position = list(self.latest_ros2_command.position)
            # 如果没有位置命令，使用当前位置
            if not cmd_msg.position and self.latest_isaac_state:
                cmd_msg.position = list(self.latest_isaac_state.position)
        elif self.control_mode == 'velocity':
            cmd_msg.velocity = list(self.latest_ros2_command.velocity)
        elif self.control_mode == 'both':
            cmd_msg.position = list(self.latest_ros2_command.position)
            cmd_msg.velocity = list(self.latest_ros2_command.velocity)
            # 如果缺少位置，使用当前位置
            if not cmd_msg.position and self.latest_isaac_state:
                cmd_msg.position = list(self.latest_isaac_state.position)

        # 确保关节名称匹配
        if not cmd_msg.name:
            if self.joint_names:
                cmd_msg.name = self.joint_names
            elif self.latest_isaac_state:
                cmd_msg.name = list(self.latest_isaac_state.name)
            else:
                return  # 无法确定关节名称

        self.isaac_joint_command_pub.publish(cmd_msg)

    def _publish_zero_command(self):
        """发布零速度命令（保持当前位置）"""
        if self.latest_isaac_state is None:
            return

        cmd_msg = JointState()
        cmd_msg.header.stamp = self.get_clock().now().to_msg()
        cmd_msg.name = list(self.latest_isaac_state.name)
        cmd_msg.position = list(self.latest_isaac_state.position)
        cmd_msg.velocity = [0.0] * len(cmd_msg.name)

        self.isaac_joint_command_pub.publish(cmd_msg)


def main(args=None):
    rclpy.init(args=args)
    node = IsaacSimBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
