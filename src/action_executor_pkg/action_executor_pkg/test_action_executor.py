"""
测试ActionExecutorNode的示例脚本
针对星动机器人的Q5的双臂开发的action接口测试脚本

演示如何调用action_executor服务执行任务
"""

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from magpie_interfaces.action import ExecuteTaskSequence
import json


class TestClient(Node):
    """测试客户端节点"""
    
    def __init__(self):
        super().__init__('test_action_executor_client')

        # 创建 ActionClient
        self.client = ActionClient(self, ExecuteTaskSequence, '/action_executor/execute')

        self.get_logger().info("Test Action client started. Waiting for ActionServer...")
    
    def wait_for_service(self, timeout_sec=5.0):
        """等待 ActionServer 可用"""
        if not self.client.wait_for_server(timeout_sec=timeout_sec):
            self.get_logger().error(
                f"ActionServer '/action_executor/execute' not available after {timeout_sec}s"
            )
            return False
        return True
    
    def send_task(self, vlm_json_str: str):
        """
        发送任务到action_executor
        
        Args:
            vlm_json_str: VLM返回的JSON字符串
        
        Returns:
            VlmCommand.Response: 服务响应
        """
        goal = ExecuteTaskSequence.Goal()
        goal.task_json = vlm_json_str

        self.get_logger().info("Sending ExecuteTaskSequence goal to action_executor...")

        send_goal_future = self.client.send_goal_async(
            goal,
            feedback_callback=self.feedback_callback,
        )
        rclpy.spin_until_future_complete(self, send_goal_future)

        goal_handle = send_goal_future.result()
        if not goal_handle.accepted:
            self.get_logger().error("Goal rejected by ActionExecutor")
            return None

        self.get_logger().info("Goal accepted, waiting for result...")
        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)

        result = result_future.result().result
        return result

    def feedback_callback(self, feedback_msg):
        fb = feedback_msg.feedback
        self.get_logger().info(
            f"[Feedback] {fb.current_index}/{fb.total} "
            f"action={fb.current_action_type} msg={fb.message}"
        )


def main(args=None):
    rclpy.init(args=args)
    
    test_client = TestClient()
    
    # 等待服务可用
    if not test_client.wait_for_service():
        test_client.get_logger().error("Service not available. Exiting.")
        test_client.destroy_node()
        rclpy.shutdown()
        return
    
    # 示例1: 简单的moveTo任务
    example_task = {
        "say": "移动到红色杯子",
        "task": "移动到红色杯子",
        "acts": [
            ["moveTo", "red_cup"]
        ],
        "objs": {
            "red_cup": [248, 497, 383, 912]
        }
    }
    
    # 将任务转换为JSON字符串
    task_json = json.dumps(example_task, ensure_ascii=False)
    
    test_client.get_logger().info("=" * 60)
    test_client.get_logger().info("Example Task:")
    test_client.get_logger().info(task_json)
    test_client.get_logger().info("=" * 60)
    
    # 发送任务
    result = test_client.send_task(task_json)

    # 打印结果
    test_client.get_logger().info("=" * 60)
    test_client.get_logger().info("Result:")
    if result is not None:
        test_client.get_logger().info(f"  Success: {result.success}")
        test_client.get_logger().info(f"  Actions executed: {result.actions_executed}")
        test_client.get_logger().info(f"  Error message: {result.error_message}")
        if result.result_json:
            test_client.get_logger().info(f"  Result JSON: {result.result_json}")
    else:
        test_client.get_logger().info("  No result (goal rejected or error)")
    test_client.get_logger().info("=" * 60)
    
    test_client.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
