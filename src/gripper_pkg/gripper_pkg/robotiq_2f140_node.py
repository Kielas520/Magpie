import os
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool

from gripper_pkg.robotiq_2f140_agent import Robotiq2F140Agent


class Robotiq2F140Node(Node):
    def __init__(self):
        super().__init__('robotiq_2f140_node')

        self.declare_parameter('serial_port', '/dev/ttyUSB0')
        self.declare_parameter('baudrate', 115200)
        self.declare_parameter('slave_address', 9)
        self.declare_parameter('speed', 128)
        self.declare_parameter('force', 128)
        self.declare_parameter('grip_position', 200)
        self.declare_parameter('retry_interval', 2.0)

        self.serial_port = self.get_parameter('serial_port').get_parameter_value().string_value
        self.baudrate = self.get_parameter('baudrate').get_parameter_value().integer_value
        self.slave_address = self.get_parameter('slave_address').get_parameter_value().integer_value
        self.default_speed = self.get_parameter('speed').get_parameter_value().integer_value
        self.default_force = self.get_parameter('force').get_parameter_value().integer_value
        self.grip_position = self.get_parameter('grip_position').get_parameter_value().integer_value
        retry_interval = self.get_parameter('retry_interval').get_parameter_value().double_value

        self.gripper = None
        self._try_connect()

        if self.gripper is None:
            self.get_logger().warn(
                f'串口 {self.serial_port} 未就绪，每 {retry_interval}s 重试...'
            )
            self.retry_timer = self.create_timer(retry_interval, self._try_connect)

        self.subscription = self.create_subscription(
            Bool,
            '/gripper',
            self.gripper_callback,
            10,
        )

    def _try_connect(self):
        if self.gripper is not None:
            return
        if not os.path.exists(self.serial_port):
            return
        try:
            self.gripper = Robotiq2F140Agent(self.serial_port, self.baudrate, self.slave_address)
            self.get_logger().info(
                f'Robotiq 2F-140 已连接 | 串口: {self.serial_port} | 波特率: {self.baudrate}'
            )
            if hasattr(self, 'retry_timer'):
                self.retry_timer.cancel()
        except Exception as e:
            self.get_logger().warn(f'连接夹爪失败: {e}')

    def gripper_callback(self, msg: Bool):
        if self.gripper is None:
            self.get_logger().warn('夹爪未连接，忽略指令')
            return

        try:
            if msg.data:
                self.get_logger().info(f'夹取 (grip pos={self.grip_position})')
                self.gripper.grip(position=self.grip_position,
                                  speed=self.default_speed,
                                  force=self.default_force)
            else:
                self.get_logger().info('释放 (release)')
                self.gripper.release(speed=self.default_speed,
                                     force=self.default_force)
        except Exception as e:
            self.get_logger().error(f'夹爪通信失败: {e}')


def main(args=None):
    rclpy.init(args=args)
    node = Robotiq2F140Node()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
