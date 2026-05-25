#!/usr/bin/env python3

import math
import time

import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer, GoalResponse, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.time import Time
from rclpy.duration import Duration
import tf2_ros

from baige_interfaces.action import ExecutePose
from geometry_msgs.msg import PoseStamped


def _position_distance(p1: PoseStamped, p2: PoseStamped) -> float:
    """仅比较位置的欧式距离，用于收敛判定。"""
    dx = p1.pose.position.x - p2.pose.position.x
    dy = p1.pose.position.y - p2.pose.position.y
    dz = p1.pose.position.z - p2.pose.position.z
    return math.sqrt(dx * dx + dy * dy + dz * dz)


class ExecutePositionActionNode(Node):
    """
    将 ExecutePose action（仅关心位置部分）适配到
    ruckig_position_node 的桥接节点。

    - 只用于驱动 3D 位置 Ruckig（x, y, z）
    - 仍复用 ExecutePose action 类型，方便与现有接口兼容
    - 姿态字段会原样透传给 ruckig_position_node（其内部只用 xyz）
    """

    def __init__(self) -> None:
        super().__init__("execute_position_action_node")

        # 允许 action 执行回调与订阅回调并发运行（否则 execute_callback 阻塞会导致收不到 next_ee_pose）
        self._cb_group = ReentrantCallbackGroup()

        # 判定到达的容差和超时时间
        self.declare_parameter("position_tolerance", 0.03)  # 9mm
        self.declare_parameter("timeout_sec", 20.0)
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("ee_frame", "tool0")
        self.declare_parameter("tf_timeout_sec", 0.5)

        self.position_tolerance = (
            self.get_parameter("position_tolerance")
            .get_parameter_value()
            .double_value
        )
        self.timeout_sec = (
            self.get_parameter("timeout_sec").get_parameter_value().double_value
        )
        self.base_frame = self.get_parameter("base_frame").get_parameter_value().string_value
        self.ee_frame = self.get_parameter("ee_frame").get_parameter_value().string_value
        self.tf_timeout_sec = (
            self.get_parameter("tf_timeout_sec").get_parameter_value().double_value
        )

        # 发布给 ruckig_position_node 的目标位姿（其内部只会用 position xyz）
        self._target_pub = self.create_publisher(PoseStamped, "target_ee_pose", 10)

        # 发布给 ruckig_position_node：重置当前起点（只用 position xyz）
        self._reset_pub = self.create_publisher(
            PoseStamped, "reset_current_ee_pose", 10
        )

        # TF2：读取 base_frame -> ee_frame 的实际位姿
        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)

        # 订阅位置 Ruckig 节点输出的当前末端位姿
        self._current_pose = None
        self._current_pose_sub = self.create_subscription(
            PoseStamped,
            "next_ee_pose",
            self._current_pose_cb,
            10,
            callback_group=self._cb_group,
        )

        # ActionServer：这里仍然使用 ExecutePose 类型，但语义上只要求位置收敛
        # 注意：此处名称需与上游 action_executor_node 中使用的 action 名 '/execute_pose' 一致
        self._action_server = ActionServer(
            self,
            ExecutePose,
            "/execute_pose",
            execute_callback=self.execute_callback,
            goal_callback=self.goal_callback,
            cancel_callback=self.cancel_callback,
            callback_group=self._cb_group,
        )

        self.get_logger().info(
            "ExecutePositionActionNode started, providing '/execute_pose' action."
        )

    @staticmethod
    def _highlight_success(text: str) -> str:
        """终端支持 ANSI 时显示加粗绿色文本。"""
        return f"\033[1;32m{text}\033[0m"

    # === 回调 ===

    def _current_pose_cb(self, msg: PoseStamped) -> None:
        self._current_pose = msg

    def goal_callback(self, goal_request) -> GoalResponse:
        # 如有需要可以检查 frame_id，目前全部接受
        self.get_logger().info("Received new ExecutePosition goal")
        return GoalResponse.ACCEPT

    def cancel_callback(self, goal_handle) -> CancelResponse:
        self.get_logger().info("Cancel request received for ExecutePosition")
        return CancelResponse.ACCEPT

    def execute_callback(self, goal_handle):
        """
        同步执行：等待位置 Ruckig 将末端移动到目标附近或超时。
        只以 xyz 距离作为收敛标准。
        """
        request = goal_handle.request
        target_pose: PoseStamped = request.target_pose

        result = ExecutePose.Result()

        if target_pose is None:
            result.success = False
            result.error_message = "target_pose is empty"
            goal_handle.abort()
            return result

        self.get_logger().info(
            "ExecutePosition goal received, target frame_id=%s "
            "pos=(%.3f, %.3f, %.3f)"
            % (
                target_pose.header.frame_id,
                target_pose.pose.position.x,
                target_pose.pose.position.y,
                target_pose.pose.position.z,
            )
        )

        # 先读取真实 tool0 的 TF 位姿，用它重置 Ruckig 起点
        try:
            t = self._tf_buffer.lookup_transform(
                self.base_frame,
                self.ee_frame,
                Time(),
                timeout=Duration(seconds=float(self.tf_timeout_sec)),
            )
            reset_pose = PoseStamped()
            reset_pose.header.frame_id = self.base_frame
            reset_pose.header.stamp = self.get_clock().now().to_msg()
            reset_pose.pose.position.x = float(t.transform.translation.x)
            reset_pose.pose.position.y = float(t.transform.translation.y)
            reset_pose.pose.position.z = float(t.transform.translation.z)
            # orientation 不使用，保持默认 0
            self._reset_pub.publish(reset_pose)
            self.get_logger().info(
                "ExecutePosition reset Ruckig current from TF (%s->%s): (%.3f, %.3f, %.3f)"
                % (
                    self.base_frame,
                    self.ee_frame,
                    reset_pose.pose.position.x,
                    reset_pose.pose.position.y,
                    reset_pose.pose.position.z,
                )
            )
            time.sleep(0.05)
        except Exception as e:
            self.get_logger().warn(
                "ExecutePosition failed to lookup TF (%s->%s) for reset: %s"
                % (self.base_frame, self.ee_frame, str(e))
            )

        # 直接发送目标 Pose（包含姿态，但 ruckig_position_node 只会用 xyz）
        for _ in range(1):
            self._target_pub.publish(target_pose)
            time.sleep(0.05)

        start_time = self.get_clock().now()
        start_dist = None
        rate_sleep = 0.05  # 20Hz 轮询
        last_debug_print_wall = time.time()
        debug_print_interval_sec = 1.0  # 每隔 1s 打印一次进度，避免刷屏
        first_pose_received = False

        while rclpy.ok():
            # 处理取消请求
            if goal_handle.is_cancel_requested:
                self.get_logger().warn(
                    "ExecutePosition goal cancelled by client; aborting."
                )
                result.success = False
                result.error_message = "Cancelled"
                goal_handle.canceled()
                return result

            # 超时判断
            elapsed = (self.get_clock().now() - start_time).nanoseconds / 1e9
            if elapsed > self.timeout_sec:
                self.get_logger().error(
                    "ExecutePosition timeout after %.1fs (tolerance=%.3fm)"
                    % (elapsed, self.position_tolerance)
                )
                if self._current_pose is not None:
                    dist_timeout = _position_distance(self._current_pose, target_pose)
                    self.get_logger().error(
                        "ExecutePosition timeout details: dist=%.4fm current=(%.3f, %.3f, %.3f) target=(%.3f, %.3f, %.3f)"
                        % (
                            dist_timeout,
                            self._current_pose.pose.position.x,
                            self._current_pose.pose.position.y,
                            self._current_pose.pose.position.z,
                            target_pose.pose.position.x,
                            target_pose.pose.position.y,
                            target_pose.pose.position.z,
                        )
                    )
                result.success = False
                result.error_message = "Timeout while moving to target position"
                goal_handle.abort()
                return result

            # 如果还没收到当前位姿，就再等等
            if self._current_pose is None:
                now_wall = time.time()
                if now_wall - last_debug_print_wall >= debug_print_interval_sec:
                    last_debug_print_wall = now_wall
                    self.get_logger().info(
                        "ExecutePosition waiting for /next_ee_pose... elapsed=%.2fs"
                        % elapsed
                    )
                time.sleep(rate_sleep)
                continue
            elif not first_pose_received:
                first_pose_received = True
                self.get_logger().info(
                    "ExecutePosition received first /next_ee_pose: (%.3f, %.3f, %.3f) frame_id=%s"
                    % (
                        self._current_pose.pose.position.x,
                        self._current_pose.pose.position.y,
                        self._current_pose.pose.position.z,
                        self._current_pose.header.frame_id,
                    )
                )

            dist = _position_distance(self._current_pose, target_pose)
            if start_dist is None:
                # 初始化起始距离，用于 progress 计算，避免除零
                start_dist = max(dist, self.position_tolerance)
                self.get_logger().info(
                    "ExecutePosition start distance initialized: start_dist=%.4fm (tolerance=%.4fm)"
                    % (start_dist, self.position_tolerance)
                )

            # 计算 progress (0.0 ~ 1.0) 和估算剩余时间
            progress = max(0.0, min(1.0, 1.0 - dist / start_dist))
            time_remaining = max(self.timeout_sec - elapsed, 0.0)

            # 发布反馈（沿用 ExecutePose.Feedback，只是语义上代表“位置执行进度”）
            feedback = ExecutePose.Feedback()
            feedback.current_pose = self._current_pose
            feedback.progress = float(progress)
            feedback.time_remaining = float(time_remaining)
            goal_handle.publish_feedback(feedback)

            now_wall = time.time()
            if now_wall - last_debug_print_wall >= debug_print_interval_sec:
                last_debug_print_wall = now_wall
                self.get_logger().info(
                    "ExecutePosition progress: elapsed=%.2fs dist=%.4fm progress=%.1f%% current=(%.3f, %.3f, %.3f) target=(%.3f, %.3f, %.3f)"
                    % (
                        elapsed,
                        dist,
                        progress * 100.0,
                        self._current_pose.pose.position.x,
                        self._current_pose.pose.position.y,
                        self._current_pose.pose.position.z,
                        target_pose.pose.position.x,
                        target_pose.pose.position.y,
                        target_pose.pose.position.z,
                    )
                )

            # 收敛判定：只看位置距离
            if dist < self.position_tolerance:
                self.get_logger().info(
                    self._highlight_success(
                        "========== ExecutePosition 已到达目标 ==========\n"
                        "distance=%.4fm < tolerance=%.4fm\n"
                        "==============================================="
                        % (dist, self.position_tolerance)
                    )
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
    node = ExecutePositionActionNode()
    try:
        executor = MultiThreadedExecutor(num_threads=2)
        executor.add_node(node)
        executor.spin()
    except KeyboardInterrupt:
        node.get_logger().info("Shutting down ExecutePositionActionNode...")
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

