import rclpy
from rclpy.node import Node

from magpie_interfaces.srv import VlmCommand


class VoiceCommandNode(Node):
    """语音指令节点：负责把语音转换成文本，并调用 /vlm/task_command 服务。

    说明：
    - 语音采集与识别（ASR）逻辑由你来实现，这里只预留接口与占位函数。
    - 当前示例中使用一个占位方法 `get_command_text_from_voice`，你可以在其中
      接入任意语音识别 SDK 或本地模型。
    """

    def __init__(self) -> None:
        super().__init__('voice_command_node')

        # 创建到 /vlm/task_command 的服务客户端
        self._vlm_client = self.create_client(VlmCommand, '/vlm/task_command')

        # 可以在这里创建定时器/订阅者来触发语音识别
        # 例如：每隔一段时间从麦克风采集一次语音并发送指令
        # 这里先给出一个占位定时器示例，你可以按需要修改或删除
        timer_period = 0.0  # 设置为 0 先禁用，如需定时触发改为 >0 的秒数
        if timer_period > 0.0:
            self._timer = self.create_timer(timer_period, self._timer_callback)
        else:
            self._timer = None

        self.get_logger().info('VoiceCommandNode 已启动，等待语音指令逻辑实现...')

    # =========================
    # 语音 → 文本：由你实现
    # =========================
    def get_command_text_from_voice(self) -> str:
        """从语音输入中获取文本指令（占位函数，需要你自己实现）。

        返回值：
            str: 要发给 VLM 的中文自然语言指令，
                 例如 '请找到画面中的白色方块和红色水杯'
        """
        # TODO: 在这里实现：
        #  1. 采集麦克风音频
        #  2. 调用 ASR / 语音识别接口
        #  3. 返回识别得到的文本
        raise NotImplementedError('请在 get_command_text_from_voice 中实现语音转文本逻辑')

    def _timer_callback(self) -> None:
        """如果你使用定时器方式触发语音识别，可以在这里调用。"""
        try:
            command_text = self.get_command_text_from_voice()
        except NotImplementedError as e:
            self.get_logger().warning(f'语音识别未实现：{e}')
            return
        except Exception as e:
            self.get_logger().error(f'获取语音指令失败: {e}')
            return

        if not command_text:
            self.get_logger().warning('识别到的语音文本为空，跳过本次调用')
            return

        # 示例：你可以在这里检查/修改命令文本
        self.get_logger().info(f'识别到语音指令文本: "{command_text}"')

        # 调用 /vlm/task_command 服务
        self.call_vlm_service(command_text)

    # =========================
    # 调用 /vlm/task_command
    # =========================
    def call_vlm_service(self, command: str) -> None:
        """向 /vlm/task_command 发送文本指令。"""
        if not self._vlm_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().warning('/vlm/task_command 服务不可用')
            return

        request = VlmCommand.Request()
        request.command = command

        self.get_logger().info(f'准备调用 /vlm/task_command: "{command}"')
        future = self._vlm_client.call_async(request)
        future.add_done_callback(self._vlm_response_callback)

    def _vlm_response_callback(self, future) -> None:
        try:
            response = future.result()
        except Exception as e:
            self.get_logger().error(f'/vlm/task_command 调用失败: {e}')
            return

        # 这里只是简单打印，你可以根据需要做后续处理
        self.get_logger().info(
            f'/vlm/task_command 响应: success={response.success}, '
            f'message="{response.message}", result_json="{response.result_json}"'
        )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = VoiceCommandNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

