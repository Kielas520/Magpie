import os
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64

from gripper_pkg.claw_agent import ChangingTekClawAgent


class GripperNode(Node):
    def __init__(self):
        super().__init__('gripper_node')

        self.declare_parameter('serial_port', '/dev/ttyUSB0')
        self.declare_parameter('baudrate', 115200)
        self.declare_parameter('speed', 80)
        self.declare_parameter('force', 100)
        self.declare_parameter('retry_interval', 2.0)

        self.serial_port = self.get_parameter('serial_port').get_parameter_value().string_value
        self.baudrate = self.get_parameter('baudrate').get_parameter_value().integer_value
        self.speed = self.get_parameter('speed').get_parameter_value().integer_value
        self.force = self.get_parameter('force').get_parameter_value().integer_value
        retry_interval = self.get_parameter('retry_interval').get_parameter_value().double_value

        self.claw = None
        self._try_connect()

        if self.claw is None:
            self.get_logger().warn(
                f'串口 {self.serial_port} 未就绪，每 {retry_interval}s 重试...'
            )
            self.retry_timer = self.create_timer(retry_interval, self._try_connect)

        self.subscription = self.create_subscription(
            Float64,
            '/gripper_cmd',
            self.gripper_cmd_callback,
            10
        )

    def _try_connect(self):
        if self.claw is not None:
            return
        if not os.path.exists(self.serial_port):
            return
        try:
            claw = ChangingTekClawAgent(self.serial_port, self.baudrate)
            claw.global_speed = self.speed
            claw.global_force = self.force
            self.claw = claw
            self.get_logger().info(
                f'夹爪节点已启动 | 串口: {self.serial_port} | 波特率: {self.baudrate}'
            )
            if hasattr(self, 'retry_timer'):
                self.retry_timer.cancel()
        except Exception as e:
            self.get_logger().warn(f'连接串口失败: {e}')

    def gripper_cmd_callback(self, msg: Float64):
        if self.claw is None:
            self.get_logger().warn('夹爪未连接，忽略指令')
            return

        value = msg.data

        try:
            if value <= 0.0:
                self.get_logger().info('收到指令: 夹取 (grip)')
                self.claw.grip()
            elif value >= 1.0:
                self.get_logger().info('收到指令: 释放 (release)')
                self.claw.release()
            else:
                # 0.0~1.0 之间线性插值: 0.0=全闭合(grip_position), 1.0=全张开(release_position)
                position = int(
                    self.claw.grip_position
                    + value * (self.claw.release_position - self.claw.grip_position)
                )
                self.get_logger().info(f'收到指令: 移动到位置 {position} (比例 {value:.2f})')
                self.claw.grip(position=position)
        except Exception as e:
            self.get_logger().error(f'夹爪通信失败: {e}')


def main(args=None):
    rclpy.init(args=args)
    node = GripperNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
