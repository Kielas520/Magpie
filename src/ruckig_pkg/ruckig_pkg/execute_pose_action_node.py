#!/usr/bin/env python3

import math
import time

import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer, GoalResponse, CancelResponse

from baige_interfaces.action import ExecutePose
from geometry_msgs.msg import PoseStamped


def _position_distance(p1: PoseStamped, p2: PoseStamped) -> float:
    """仅比较位置的欧式距离，用于收敛判定。"""
    dx = p1.pose.position.x - p2.pose.position.x
    dy = p1.pose.position.y - p2.pose.position.y
    dz = p1.pose.position.z - p2.pose.position.z
    return math.sqrt(dx * dx + dy * dy + dz * dz)


class ExecutePoseActionNode(Node):
    """将 ExecutePose action 适配到现有 ruckig 轨迹节点的桥接节点。"""

    def __init__(self) -> None:
        super().__init__("execute_pose_action_node")

        # 判定到达的容差和超时时间
        self.declare_parameter("position_tolerance", 0.009)  # 9mm
        self.declare_parameter("timeout_sec", 20.0)

        self.position_tolerance = (
            self.get_parameter("position_tolerance")
            .get_parameter_value()
            .double_value
        )
        self.timeout_sec = (
            self.get_parameter("timeout_sec").get_parameter_value().double_value
        )

        # 发布给 ruckig 轨迹节点的目标位姿（ruckig_pose_trajectory_node 订阅该话题）
        self._target_pub = self.create_publisher(PoseStamped, "target_ee_pose", 10)

        # 订阅 ruckig 轨迹节点当前规划输出的末端位姿
        self._current_pose = None
        self._current_pose_sub = self.create_subscription(
            PoseStamped, "next_ee_pose", self._current_pose_cb, 10
        )

        # ExecutePose ActionServer，提供 /execute_pose 接口
        self._action_server = ActionServer(
            self,
            ExecutePose,
            "/execute_pose",
            execute_callback=self.execute_callback,
            goal_callback=self.goal_callback,
            cancel_callback=self.cancel_callback,
        )

        self.get_logger().info(
            "ExecutePoseActionNode started, providing '/execute_pose' action."
        )

    # === 回调 ===

    def _current_pose_cb(self, msg: PoseStamped) -> None:
        self._current_pose = msg

    def goal_callback(self, goal_request) -> GoalResponse:
        # 这里可以根据需要检查 frame_id / 约束，目前全部接受
        self.get_logger().info("Received new ExecutePose goal")
        return GoalResponse.ACCEPT

    def cancel_callback(self, goal_handle) -> CancelResponse:
        self.get_logger().info("Cancel request received for ExecutePose")
        return CancelResponse.ACCEPT

    def execute_callback(self, goal_handle):
        """同步执行：等待 ruckig 将末端移动到目标附近或超时。"""
        request = goal_handle.request
        target_pose: PoseStamped = request.target_pose

        result = ExecutePose.Result()

        if target_pose is None:
            result.success = False
            result.error_message = "target_pose is empty"
            goal_handle.abort()
            return result

        self.get_logger().info(
            "ExecutePose goal received, target frame_id=%s "
            "pos=(%.3f, %.3f, %.3f) "
            "quat=(%.3f, %.3f, %.3f, %.3f)"
            % (
                target_pose.header.frame_id,
                target_pose.pose.position.x,
                target_pose.pose.position.y,
                target_pose.pose.position.z,
                target_pose.pose.orientation.x,
                target_pose.pose.orientation.y,
                target_pose.pose.orientation.z,
                target_pose.pose.orientation.w,
            )
        )

        # 直接使用上游传入的完整 target_pose（位置 + 姿态），
        # 姿态由 action_executor_node 通过参数 ee_down_orientation_* 控制。
        for _ in range(1):
            self._target_pub.publish(target_pose)
            time.sleep(0.05)

        start_time = self.get_clock().now()
        start_dist = None
        rate_sleep = 0.05  # 20Hz 轮询

        while rclpy.ok():
            # 处理取消请求
            if goal_handle.is_cancel_requested:
                self.get_logger().warn("ExecutePose goal cancelled by client")
                result.success = False
                result.error_message = "Cancelled"
                goal_handle.canceled()
                return result

            # 超时判断
            elapsed = (self.get_clock().now() - start_time).nanoseconds / 1e9
            if elapsed > self.timeout_sec:
                self.get_logger().error(
                    "ExecutePose timeout after %.1fs (tolerance=%.3fm)"
                    % (elapsed, self.position_tolerance)
                )
                result.success = False
                result.error_message = "Timeout while moving to target pose"
                goal_handle.abort()
                return result

            # 如果还没收到当前位姿，就再等等
            if self._current_pose is None:
                time.sleep(rate_sleep)
                continue

            dist = _position_distance(self._current_pose, target_pose)
            if start_dist is None:
                # 初始化起始距离，用于 progress 计算，避免除零
                start_dist = max(dist, self.position_tolerance)

            # 计算 progress (0.0 ~ 1.0) 和估算剩余时间
            progress = max(0.0, min(1.0, 1.0 - dist / start_dist))
            time_remaining = max(self.timeout_sec - elapsed, 0.0)

            # 发布反馈
            feedback = ExecutePose.Feedback()
            feedback.current_pose = self._current_pose
            feedback.progress = float(progress)
            feedback.time_remaining = float(time_remaining)
            goal_handle.publish_feedback(feedback)

            # 收敛判定
            if dist < self.position_tolerance:
                self.get_logger().info(
                    "ExecutePose reached target, distance=%.4fm" % dist
                )
                result.success = True
                result.error_message = ""
                goal_handle.succeed()
                return result

            time.sleep(rate_sleep)

        # 如果 rclpy 不再 ok，认为失败
        result.success = False
        result.error_message = "rclpy not ok"
        goal_handle.abort()
        return result


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ExecutePoseActionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Shutting down ExecutePoseActionNode...")
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

