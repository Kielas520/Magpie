"""
ActionExecutorNode: 动作执行节点

职责：
- 接收VLM的JSON输出
- 解析动作序列
- 协调各个执行器执行动作
- 管理动作执行状态

MVP版本：只支持moveTo动作
"""

import time
import traceback
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.time import Time
from rclpy.duration import Duration
from magpie_interfaces.action import ExecutePose, ExecuteTaskSequence
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Bool
import json
import tf2_ros
from .executors.atomic_actions import execute_move_to, execute_grip, execute_release, execute_grasp
from .object_pose_manager import ObjectPoseManager
from .grasp_candidate_manager import GraspCandidateManager


class ActionExecutorNode(Node):
    """动作执行节点 - MVP版本"""
    
    def __init__(self):
        super().__init__('action_executor_node')
        
        # 参数声明
        self.declare_parameter('move_to_z_offset', 0.12)  # 移动到物体上方的高度偏移（米）
        self.declare_parameter('move_to_x_offset', -0.05)  # moveTo: x 方向偏移（米）
        self.declare_parameter('move_to_y_offset', 0.02)  # moveTo: y 方向偏移（米）
        self.declare_parameter('grasp_timeout_sec', 5.0)    # grasp 动作等待抓取候选超时 (s)
        self.declare_parameter('grasp_min_score', 0.0)    # grasp 动作最低抓取得分阈值
        self.declare_parameter('grasp_candidate_timeout_sec', 3.0)  # 抓取候选过期时间 (s)
        self.declare_parameter('move_to_z_min_clamp', 0.2)  # moveTo 悬停最低 z 限制（米，0=不限制）
        self.declare_parameter('move_to_grip_z_offset', -0.05)  # 移动到物体上方的高度偏移（米）
        self.declare_parameter('grip_z_clamp', 0.14)  # grip 下探最低 z 限制（米，防止碰撞桌面）
        self.declare_parameter('action_timeout_sec', 20.0)  # Action执行超时时间（秒）
        self.declare_parameter('pose_timeout_sec', 2.0)  # 位姿超时时间（秒）
        self.declare_parameter('pose_wait_timeout_sec', 3.0)  # moveTo/grip：等待物体位姿可用（秒）
        self.declare_parameter('pose_wait_poll_sec', 0.03)  # 上述等待的轮询间隔（秒）
        # moveTo 动态跟踪参数
        self.declare_parameter('move_to_tracking_timeout_sec', 8.0)
        self.declare_parameter('move_to_replan_pos_thresh', 0.04)
        self.declare_parameter('move_to_poll_sec', 0.05)
        self.declare_parameter('move_to_lock_xy_thresh', 0.08)
        self.declare_parameter('move_to_lock_z_margin', 0.10)
        self.declare_parameter('move_to_pose_jump_reject', 0.08)
        self.declare_parameter('move_to_final_hover_timeout_sec', 6.0)
        # 位姿话题配置
        self.declare_parameter('pose_topic', '/object_pose/predicted')
        self.declare_parameter('pose_topic_fallback', '/object_pose/target')
        self.declare_parameter('use_predicted_pose', True)
        # 兼容旧参数名（已弃用）
        self.declare_parameter('tf_wait_timeout_sec', 6.0)
        self.declare_parameter('tf_wait_poll_sec', 0.1)
        # 末端“朝下”固定姿态（可根据实际机械臂标定调整）
        # 默认四元数由用户标定提供，(机械手向下抓取) [0.500, 0.691, 0.433, 0.291] 机械手坐标系下的四元数
        self.declare_parameter('ee_down_orientation_x', 0.500)
        self.declare_parameter('ee_down_orientation_y', 0.691)
        self.declare_parameter('ee_down_orientation_z', 0.433)
        self.declare_parameter('ee_down_orientation_w', 0.291)
        
        # 获取参数
        self.move_to_height_offset = self.get_parameter('move_to_z_offset').get_parameter_value().double_value
        self.grasp_timeout_sec = self.get_parameter('grasp_timeout_sec').get_parameter_value().double_value
        self.grasp_min_score = self.get_parameter('grasp_min_score').get_parameter_value().double_value
        self.grasp_candidate_timeout_sec = self.get_parameter('grasp_candidate_timeout_sec').get_parameter_value().double_value
        self.move_to_x_offset = self.get_parameter('move_to_x_offset').get_parameter_value().double_value
        self.move_to_y_offset = self.get_parameter('move_to_y_offset').get_parameter_value().double_value
        self.move_to_z_min_clamp = self.get_parameter('move_to_z_min_clamp').get_parameter_value().double_value
        self.move_to_grip_z_offset = self.get_parameter('move_to_grip_z_offset').get_parameter_value().double_value
        self.grip_z_clamp = self.get_parameter('grip_z_clamp').get_parameter_value().double_value
        self.action_timeout_sec = self.get_parameter('action_timeout_sec').get_parameter_value().double_value
        self.pose_timeout_sec = self.get_parameter('pose_timeout_sec').get_parameter_value().double_value
        self.pose_wait_timeout_sec = self.get_parameter('pose_wait_timeout_sec').get_parameter_value().double_value
        self.pose_wait_poll_sec = self.get_parameter('pose_wait_poll_sec').get_parameter_value().double_value
        self.move_to_tracking_timeout_sec = self.get_parameter(
            'move_to_tracking_timeout_sec'
        ).get_parameter_value().double_value
        self.move_to_replan_pos_thresh = self.get_parameter(
            'move_to_replan_pos_thresh'
        ).get_parameter_value().double_value
        self.move_to_poll_sec = self.get_parameter('move_to_poll_sec').get_parameter_value().double_value
        self.move_to_lock_xy_thresh = self.get_parameter(
            'move_to_lock_xy_thresh'
        ).get_parameter_value().double_value
        self.move_to_lock_z_margin = self.get_parameter(
            'move_to_lock_z_margin'
        ).get_parameter_value().double_value
        self.move_to_pose_jump_reject = self.get_parameter(
            'move_to_pose_jump_reject'
        ).get_parameter_value().double_value
        self.move_to_final_hover_timeout_sec = self.get_parameter(
            'move_to_final_hover_timeout_sec'
        ).get_parameter_value().double_value
        self.use_predicted_pose = self.get_parameter('use_predicted_pose').get_parameter_value().bool_value
        legacy_tf_wait_timeout_sec = self.get_parameter('tf_wait_timeout_sec').get_parameter_value().double_value
        legacy_tf_wait_poll_sec = self.get_parameter('tf_wait_poll_sec').get_parameter_value().double_value
        if self.pose_wait_timeout_sec == 3.0 and legacy_tf_wait_timeout_sec != 3.0:
            self.pose_wait_timeout_sec = legacy_tf_wait_timeout_sec
            self.get_logger().warn(
                "Parameter 'tf_wait_timeout_sec' is deprecated; please use 'pose_wait_timeout_sec'"
            )
        if self.pose_wait_poll_sec == 0.1 and legacy_tf_wait_poll_sec != 0.1:
            self.pose_wait_poll_sec = legacy_tf_wait_poll_sec
            self.get_logger().warn(
                "Parameter 'tf_wait_poll_sec' is deprecated; please use 'pose_wait_poll_sec'"
            )
        self.ee_down_orientation = (
            float(self.get_parameter('ee_down_orientation_x').value),
            float(self.get_parameter('ee_down_orientation_y').value),
            float(self.get_parameter('ee_down_orientation_z').value),
            float(self.get_parameter('ee_down_orientation_w').value),
        )

        pose_topic = self.get_parameter('pose_topic').get_parameter_value().string_value
        pose_topic_fallback = self.get_parameter('pose_topic_fallback').get_parameter_value().string_value
        self.pose_manager = ObjectPoseManager(
            self,
            pose_timeout_sec=float(self.pose_timeout_sec),
            topic_name=pose_topic,
            fallback_topic=pose_topic_fallback,
        )
        self.grasp_manager = GraspCandidateManager(
            self,
            timeout_sec=float(self.grasp_candidate_timeout_sec),
        )
        self._locked_object_poses: dict[str, PoseStamped] = {}
        
        
        # TF2 缓存与监听器，用于根据 object_name 查询其在 base_link 下的位姿
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # 回调组：
        # - task_cb_group: 承载 ExecuteTaskSequence 的长耗时 execute_callback
        # - action_client_cb_group: 承载 /execute_pose client 的响应回调
        # 避免“在 action execute 回调里等待另一个 action future”时发生互锁。
        self.task_cb_group = ReentrantCallbackGroup()
        self.action_client_cb_group = ReentrantCallbackGroup()
        
        # 创建Action客户端（用于控制机械臂）
        self.action_client = ActionClient(
            self,
            ExecutePose,
            '/execute_pose',
            callback_group=self.action_client_cb_group,
        )

        # 夹爪控制话题：true=close（闭合夹取），false=open（张开释放）
        self.gripper_pub = self.create_publisher(Bool, '/gripper', 10)
        self.declare_parameter('gripper_cmd_delay_sec', 0.3)  # 夹爪指令发出后的等待时间（秒）
        self.gripper_cmd_delay_sec = self.get_parameter('gripper_cmd_delay_sec').get_parameter_value().double_value

        # 创建任务执行 ActionServer（接收 VLM JSON 并执行任务序列）
        # 使用 ExecuteTaskSequence.action，goal 中的 task_json 字段承载 VLM 返回的 JSON 字符串
        self.task_action_server = ActionServer(
            self,
            ExecuteTaskSequence,
            '/action_executor/execute',
            execute_callback=self.execute_callback,
            goal_callback=self.goal_callback,
            cancel_callback=self.cancel_callback,
            callback_group=self.task_cb_group,
        )
        
        self.get_logger().info("ActionExecutorNode (MVP) started")
        self.get_logger().info(f"  - Pose topic: {pose_topic}")
        self.get_logger().info(f"  - Move to height offset: {self.move_to_height_offset}m")
        self.get_logger().info(
            f"  - Move to xy offset: ({self.move_to_x_offset}m, {self.move_to_y_offset}m)"
        )
        self.get_logger().info(f"  - Action timeout: {self.action_timeout_sec}s")
        self.get_logger().info(f"  - Pose timeout: {self.pose_timeout_sec}s")
        self.get_logger().info(
            f"  - Pose wait (moveTo/grip): timeout={self.pose_wait_timeout_sec}s, "
            f"poll={self.pose_wait_poll_sec}s"
        )
        self.get_logger().info(
            "  - moveTo tracking: "
            f"timeout={self.move_to_tracking_timeout_sec}s, "
            f"replan_thresh={self.move_to_replan_pos_thresh}m, "
            f"poll={self.move_to_poll_sec}s, "
            f"lock_xy={self.move_to_lock_xy_thresh}m, "
            f"lock_z_margin={self.move_to_lock_z_margin}m, "
            f"jump_reject={self.move_to_pose_jump_reject}m, "
            f"final_hover_timeout={self.move_to_final_hover_timeout_sec}s"
        )
        self.get_logger().info(f"  - EE fallback orientation (xyzw): {self.ee_down_orientation}")
        self.get_logger().info(f"  - Grip z clamp: {self.grip_z_clamp}m")
        self.get_logger().info(f"  - Grasp timeout: {self.grasp_timeout_sec}s, min_score: {self.grasp_min_score}")
        self.get_logger().info(f"  - Grasp candidate timeout: {self.grasp_candidate_timeout_sec}s")

    @staticmethod
    def _green(text: str) -> str:
        """终端支持 ANSI 时显示绿色文本。"""
        return f"\033[32m{text}\033[0m"
    
    def goal_callback(self, goal_request):
        """简单接受所有任务目标"""
        self.get_logger().info("Received new ExecuteTaskSequence goal")
        return GoalResponse.ACCEPT

    def cancel_callback(self, goal_handle):
        """当前不支持外部取消，直接拒绝"""
        self.get_logger().warn("Cancel request received but not supported yet")
        return CancelResponse.REJECT

    def execute_callback(self, goal_handle):
        """
        ExecuteTaskSequence Action 执行回调：
        接收 VLM JSON 并执行任务序列，同时发布进度反馈
        """
        request = goal_handle.request
        result = ExecuteTaskSequence.Result()

        try:
            # 解析JSON
            # 注意：VLM返回的JSON格式为：
            # {
            #   "say": "...",
            #   "task": "...",
            #   "acts": [["moveTo", "red_cup"], ...],
            #   "objs": {"red_cup": [248, 497, 383, 912], ...}
            # }
            result_dict = json.loads(request.task_json)
            acts = result_dict.get("acts", [])
            objs = result_dict.get("objs", {})
            
            self.get_logger().info(f"Received task with {len(acts)} action(s)")
            self.get_logger().info(f"  - Actions: {acts}")
            self.get_logger().info(f"  - Objects: {list(objs.keys())}")
            
            if not acts:
                self.get_logger().warn("No actions in task sequence")
                result.success = True
                result.error_message = ""
                result.actions_executed = 0
                result.result_json = json.dumps({"status": "no_actions"})
                goal_handle.succeed()
                return result
            for i, act in enumerate(acts):
                if not isinstance(act, list) or len(act) == 0:
                    self.get_logger().warn(f"Invalid action format at index {i}: {act}")
                    continue
                
                action_type = act[0]
                object_name = act[1] if len(act) > 1 else None
                
                # 发布进度反馈
                feedback_msg = ExecuteTaskSequence.Feedback()
                feedback_msg.current_index = i + 1
                feedback_msg.total = len(acts)
                feedback_msg.current_action_type = action_type
                feedback_msg.message = ""
                goal_handle.publish_feedback(feedback_msg)

                self.get_logger().info(
                    f"Executing action {i+1}/{len(acts)}: {action_type} "
                    f"{f'({object_name})' if object_name else ''}"
                )
                
                #执行moveTo动作
                if action_type == "moveTo":
                    if object_name is None:
                        self.get_logger().error("moveTo action requires object_name")
                        result.success = False
                        result.error_message = f"Action {i+1}: moveTo requires object_name"
                        result.actions_executed = i
                        result.result_json = ""
                        goal_handle.abort()
                        return result
                    
                    success = self._execute_move_to(object_name)
                    if not success:
                        result.success = False
                        result.error_message = f"Failed at action {i+1}: {action_type} ({object_name})"
                        result.actions_executed = i
                        result.result_json = ""
                        goal_handle.abort()
                        return result
                    self.get_logger().info(f":::::::: action {{moveTo}} 已经完成 ::::::::")
                elif action_type == "grip":
                    if object_name is None:
                        self.get_logger().error("grip action requires object_name")
                        result.success = False
                        result.error_message = f"Action {i+1}: grip requires object_name"
                        result.actions_executed = i
                        result.result_json = ""
                        goal_handle.abort()
                        return result
                    success = self._execute_grip(object_name)
                    if not success:
                        result.success = False
                        result.error_message = f"Failed at action {i+1}: {action_type} ({object_name})"
                        result.actions_executed = i
                        result.result_json = ""
                        goal_handle.abort()
                        return result
                    self.get_logger().info(f":::::::: action {{grip}} 已经完成 ::::::::")
                elif action_type == "release":
                    success = self._execute_release()
                    if not success:
                        result.success = False
                        result.error_message = f"Failed at action {i+1}: {action_type}"
                        result.actions_executed = i
                        result.result_json = ""
                        goal_handle.abort()
                        return result
                    self.get_logger().info(f":::::::: action {{release}} 已经完成 ::::::::")
                elif action_type == "grasp":
                    success = self._execute_grasp()
                    if not success:
                        result.success = False
                        result.error_message = f"Failed at action {i+1}: {action_type}"
                        result.actions_executed = i
                        result.result_json = ""
                        goal_handle.abort()
                        return result
                    self.get_logger().info(f":::::::: action {{grasp}} 已经完成 ::::::::")
                else:
                    self.get_logger().warn(
                        f"Action type '{action_type}' not implemented yet, skipping"
                    )
            
            # 所有动作执行成功right_arm_flange_link
            result.success = True
            result.error_message = ""
            result.actions_executed = len(acts)
            result.result_json = json.dumps({
                "status": "completed",
                "actions_executed": len(acts)
            })
            self.get_logger().info("Task execution completed successfully")
            goal_handle.succeed()
            return result
            
        except json.JSONDecodeError as e:
            self.get_logger().error(f"Failed to parse JSON: {e}")
            result.success = False
            result.error_message = f"JSON parsing error: {str(e)}"
            result.actions_executed = 0
            result.result_json = ""
            goal_handle.abort()
            return result
        except Exception as e:
            self.get_logger().error(f"Error executing task: {e}")
            self.get_logger().error(traceback.format_exc())
            result.success = False
            result.error_message = str(e)
            result.actions_executed = 0
            result.result_json = ""
            goal_handle.abort()
            return result
    #执行moveTo动作
    def _execute_move_to(self, object_name: str) -> bool:
        return execute_move_to(node=self, object_name=object_name)

    #执行grip动作
    def _execute_grip(self, object_name: str) -> bool:
        return execute_grip(node=self, object_name=object_name)


    #执行release动作
    def _execute_release(self) -> bool:
        return execute_release(node=self)

    #执行grasp动作（基于GraspNet抓取候选）
    def _execute_grasp(self) -> bool:
        return execute_grasp(
            node=self,
            grasp_timeout_sec=float(self.grasp_timeout_sec),
            min_score=float(self.grasp_min_score),
        )

    #执行execute_pose动作
    def _call_execute_pose_action(self, target_pose: PoseStamped) -> bool:
        # 兼容旧接口：内部委托到 executors
        from .executors.atomic_actions import call_execute_pose_action

        return call_execute_pose_action(
            node=self,
            action_client=self.action_client,
            target_pose=target_pose,
            action_timeout_sec=float(self.action_timeout_sec),
        )


def main(args=None):
    rclpy.init(args=args)
    node = ActionExecutorNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        node.get_logger().info("Shutting down...")
    finally:
        executor.remove_node(node)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
