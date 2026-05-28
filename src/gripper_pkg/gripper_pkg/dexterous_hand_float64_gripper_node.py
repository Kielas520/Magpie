"""灵巧手话题桥接：只处理 ROS 话题，不包含串口、设备与连接重试。

订阅 `gripper`（Float64）；收到 0.0（夹取）或 1.0（张开）时，将同一数值发布到
`command_out_topic`（默认 `gripper_cmd`），供 `gripper_node` 或其它驱动订阅。"""

import math

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64


class DexterousHandFloat64GripperNode(Node):
    """话题层：输入 gripper，合法指令转发到输出话题，无串口与连接逻辑。"""

    def __init__(self) -> None:
        super().__init__('dexterous_hand_float64_gripper')

        self.declare_parameter('input_topic', 'gripper')
        self.declare_parameter('command_out_topic', 'gripper_cmd')

        input_topic = self.get_parameter('input_topic').get_parameter_value().string_value
        out_topic = self.get_parameter('command_out_topic').get_parameter_value().string_value

        self._cmd_pub = self.create_publisher(Float64, out_topic, 10)

        self.create_subscription(
            Float64,
            input_topic,
            self._on_gripper_float64,
            10,
        )
        self.get_logger().info(
            f'灵巧手话题节点：订阅 {input_topic} → 转发至 {out_topic} '
            '（0.0=夹取，1.0=张开；无串口）'
        )

    def _on_gripper_float64(self, msg: Float64) -> None:
        v = float(msg.data)
        out = Float64()

        if math.isclose(v, 0.0, abs_tol=1e-9):
            self.get_logger().info('转发: 夹取 (0.0)')
            out.data = 0.0
            self._cmd_pub.publish(out)
        elif math.isclose(v, 1.0, abs_tol=1e-9):
            self.get_logger().info('转发: 张开 (1.0)')
            out.data = 1.0
            self._cmd_pub.publish(out)
        else:
            self.get_logger().warn(
                f'忽略 data={v}，仅转发 0.0（夹取）或 1.0（张开）'
            )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = DexterousHandFloat64GripperNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
