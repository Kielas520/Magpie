#!/usr/bin/env python3
"""
terminal_vlm: 终端文本 prompt → VLM 检测 → RViz 可视化。

直接在终端输入文字指令（如"找到红色杯子"），
VLM 处理当前图像，结果在 RViz 中实时显示。

用法:
  # 交互模式（逐条输入）
  python3 scripts/terminal_vlm.py

  # 单次模式
  python3 scripts/terminal_vlm.py "找到桌子上的红色杯子"
"""

import argparse
import json
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup

from magpie_interfaces.srv import VlmCommand
from magpie_interfaces.msg import ObjectPoseArray
from geometry_msgs.msg import PoseStamped


class TerminalVlmClient(Node):
    """终端 VLM 客户端：读 stdin → 调 /vlm/task_command → 打印结果。"""

    def __init__(self):
        super().__init__('terminal_vlm_client')

        self._cb_group = ReentrantCallbackGroup()
        self._client = self.create_client(
            VlmCommand, '/vlm/task_command',
            callback_group=self._cb_group,
        )

        # 可选：订阅 /object_pose/target 实时观察物体位姿
        self.create_subscription(
            ObjectPoseArray, '/object_pose/target',
            self._object_pose_cb, 10,
        )

        self.get_logger().info('Waiting for /vlm/task_command service...')
        if not self._client.wait_for_service(timeout_sec=10.0):
            self.get_logger().error(
                '/vlm/task_command not available. Is vlm_engine_pkg running?'
            )
            sys.exit(1)
        self.get_logger().info('VLM service ready.')

    def _object_pose_cb(self, msg: ObjectPoseArray):
        """打印收到的物体位姿，方便确认坐标变换是否正确。"""
        for obj in msg.objects:
            p = obj.pose.position
            self.get_logger().info(
                f'  📍 {obj.item}: '
                f'({p.x:.3f}, {p.y:.3f}, {p.z:.3f})  [frame={obj.header.frame_id}]'
            )

    def send_command(self, text: str) -> dict | None:
        """发送文字指令给 VLM，返回结果 JSON。"""
        req = VlmCommand.Request()
        req.command = text

        self.get_logger().info(f'\n=== 发送指令: "{text}" ===')

        future = self._client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=60.0)

        if not future.done():
            self.get_logger().error('VLM service timeout (60s)')
            return None

        response = future.result()
        if not response.success:
            self.get_logger().error(f'VLM failed: {response.message}')
            return None

        try:
            result = json.loads(response.result_json)
            self.get_logger().info(
                f'VLM 结果:\n{json.dumps(result, ensure_ascii=False, indent=2)}'
            )
            return result
        except json.JSONDecodeError as e:
            self.get_logger().error(f'JSON parse error: {e}')
            return None


def main():
    parser = argparse.ArgumentParser(description='Terminal VLM client')
    parser.add_argument('prompt', nargs='?', default=None,
                        help='Single prompt (omit for interactive mode)')
    args = parser.parse_args()

    rclpy.init()
    node = TerminalVlmClient()

    if args.prompt:
        # 单次模式
        node.send_command(args.prompt)
        # 等一会让 /object_pose/target 结果到达
        time.sleep(2.0)
        rclpy.spin_once(node, timeout_sec=1.0)
    else:
        # 交互模式
        print('\n' + '=' * 50)
        print('  VLM 终端交互模式')
        print('  输入文字指令，VLM 将检测当前画面中的物体')
        print('  输入空行或 Ctrl+C 退出')
        print('=' * 50 + '\n')
        try:
            while rclpy.ok():
                text = input('指令 > ').strip()
                if not text:
                    break
                node.send_command(text)
                # 等 object_pose 结果
                time.sleep(1.0)
                rclpy.spin_once(node, timeout_sec=0.5)
        except (KeyboardInterrupt, EOFError):
            print()

    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
