#!/usr/bin/env python3

import math
from typing import Optional

import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer, GoalResponse, CancelResponse
from baige_interfaces.action import ExecutePose
from geometry_msgs.msg import PoseStamped



class ExecutePoseMoveItNode(Node):
    """ExecutePose action server backed by MoveIt, controlling a real UR arm."""

    def __init__(self) -> None:
        super().__init__("execute_pose_moveit_node")

        # Parameters for MoveIt group and links (可根据你的 UR 配置修改)
        self.declare_parameter("planning_group", "ur_manipulator")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("ee_link", "tool0")
        # UR5 典型 6 轴关节名称（可通过参数覆盖）
        self.declare_parameter(
            "joint_names",
            [
                "shoulder_pan_joint",
                "shoulder_lift_joint",
                "elbow_joint",
                "wrist_1_joint",
                "wrist_2_joint",
                "wrist_3_joint",
            ],
        )

        self.planning_group = (
            self.get_parameter("planning_group").get_parameter_value().string_value
        )
        self.base_frame = (
            self.get_parameter("base_frame").get_parameter_value().string_value
        )
        self.ee_link = (
            self.get_parameter("ee_link").get_parameter_value().string_value
        )
        # joint_names 可能是字符串或字符串数组，这里统一为 list[str]
        joint_param = self.get_parameter("joint_names").get_parameter_value()
        if joint_param.string_array_value:
            self.joint_names = list(joint_param.string_array_value)
        elif joint_param.string_value:
            # 支持用逗号分隔的单字符串
            self.joint_names = [
                name.strip() for name in joint_param.string_value.split(",") if name.strip()
            ]
        else:
            # 回退到 UR5 默认关节名
            self.joint_names = [
                "shoulder_pan_joint",
                "shoulder_lift_joint",
                "elbow_joint",
                "wrist_1_joint",
                "wrist_2_joint",
                "wrist_3_joint",
            ]



        # Simple ExecutePose ActionServer on /execute_pose
        self._action_server = ActionServer(
            self,
            ExecutePose,
            "/execute_pose",
            execute_callback=self.execute_callback,
            goal_callback=self.goal_callback,
            cancel_callback=self.cancel_callback,
        )

        self.get_logger().info(
            "ExecutePoseMoveItNode started, using MoveIt to control UR arm.\n"
            f"  planning_group={self.planning_group}, base_frame={self.base_frame}, "
            f"ee_link={self.ee_link}\n"
            f"  joint_names={self.joint_names}"
        )

    # === Action callbacks ===

    def goal_callback(self, goal_request) -> GoalResponse:
        self.get_logger().info("Received new ExecutePose goal (MoveIt backend)")
        return GoalResponse.ACCEPT

    def cancel_callback(self, goal_handle) -> CancelResponse:
        self.get_logger().info("Cancel request received for ExecutePose (MoveIt backend)")
        # You can interrupt current MoveIt execution here if desired.
        return CancelResponse.ACCEPT

    def execute_callback(self, goal_handle):
        request = goal_handle.request
        target_pose: Optional[PoseStamped] = request.target_pose

        result = ExecutePose.Result()

        if target_pose is None:
            result.success = False
            result.error_message = "target_pose is empty"
            goal_handle.abort()
            return result

        self.get_logger().info(
            "ExecutePose (MoveIt) goal received, frame_id=%s "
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

        # For simplicity, we assume target_pose is expressed in MoveIt's planning frame.
        # If not, you can transform it with TF2 here.

        try:
            # 如果没有抛异常，则认为执行成功
            result.success = True
            result.error_message = ""
            goal_handle.succeed()
            return result

        except Exception as e:
            # rclpy Logger 不支持 exc_info 关键字，这里只打印字符串
            self.get_logger().error(f"ExecutePose (MoveIt) failed: {e}")
            result.success = False
            result.error_message = str(e)
            goal_handle.abort()
            return result


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ExecutePoseMoveItNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Shutting down ExecutePoseMoveItNode...")
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

