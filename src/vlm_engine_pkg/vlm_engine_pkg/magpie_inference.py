import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.action import ActionClient
from sensor_msgs.msg import Image
from std_msgs.msg import String
from cv_bridge import CvBridge
from magpie_interfaces.srv import VlmCommand, StartTracking, StopTracking
from magpie_interfaces.action import ExecuteTaskSequence
import cv2
import json
import time
import base64
import threading

# 导入你原本的类
from .vlm_core.chatbot import ChatBot
from .vlm_core.config import llm_configs
from .vlm_core.vis import draw_bbox

class VlmRobotNode(Node):
    def __init__(self):
        super().__init__('vlm_robot_node')

        # 1. 初始化 ChatBot
        self.bot = ChatBot(llm_configs["qwen3-vl-30b-instruct-4090"])
        self.bridge = CvBridge()

        # 2. 订阅摄像头图像
        self.image_sub = self.create_subscription(
            Image, '/camera/color/image_raw', self.image_callback, 5)
       # 3. 创建指令服务（使用 ReentrantCallbackGroup 避免阻塞）

        self.srv_callback_group = ReentrantCallbackGroup()
        self.command_srv = self.create_service(
            VlmCommand, '/vlm/task_command', self.command_callback,
            callback_group=self.srv_callback_group)
        # 动作执行器 ActionClient（异步调用，不阻塞 /vlm/task_command 的响应）
        # 对应 ActionExecutorNode 中的 ExecuteTaskSequence ActionServer
        self.action_executor_client = ActionClient(
            self, ExecuteTaskSequence, '/action_executor/execute'
        )

        # 4. 发布处理后的图像（可视化）
        self.image_pub = self.create_publisher(Image, '/vlm/debug_image', 10)
        self.preset_pose_pub = self.create_publisher(String, '/preset_pose', 10)

        # 5. 创建 tracking 服务客户端（用于自动启动/停止跟踪）
        self.tracking_start_client = self.create_client(
            StartTracking, '/tracking/start', callback_group=self.srv_callback_group)
        self.tracking_stop_client = self.create_client(
            StopTracking, '/tracking/stop', callback_group=self.srv_callback_group)

        self.current_frame = None
        self.current_frame_msg = None  # 保存原始 ROS Image 消息，用于传递给 tracking
        self.current_tracking_session_ids = []  # 支持多对象：当前所有跟踪 session 的 id 列表

        # 调试窗口：在独立线程中运行 cv2.imshow，避免阻塞 ROS 回调导致无响应
        self._debug_img_lock = threading.Lock()
        self._debug_img_to_show = None
        self._display_running = True
        self._display_thread = threading.Thread(target=self._display_loop, daemon=True)
        self._display_thread.start()

        self.get_logger().info("VLM Robot Node 已启动，等待指令...")

    def _display_loop(self):
        """在独立线程中刷新 OpenCV 窗口，避免在主回调里调用 imshow/waitKey 导致卡死。"""
        window_name = "VLM Debug"

        def _on_mouse(event, x, y, _flags, _param):
            """鼠标移动时在窗口标题栏显示像素坐标。"""
            try:
                cv2.setWindowTitle(window_name, f"VLM Debug  (x={x}, y={y})")
            except Exception:
                pass

        window_initialized = False
        try:
            while self._display_running:
                with self._debug_img_lock:
                    img = self._debug_img_to_show.copy() if self._debug_img_to_show is not None else None
                if img is not None:
                    if not window_initialized:
                        cv2.namedWindow(window_name)
                        cv2.setMouseCallback(window_name, _on_mouse)
                        window_initialized = True
                    cv2.imshow(window_name, img)
                key = cv2.waitKey(30)
                if key == 27:  # ESC 关闭窗口
                    cv2.destroyWindow(window_name)
        except Exception:
            pass
        finally:
            cv2.destroyAllWindows()

    def destroy_node(self, *args, **kwargs):
        self._display_running = False
        if self._display_thread.is_alive():
            self._display_thread.join(timeout=1.0)
        return super().destroy_node(*args, **kwargs)

    def image_callback(self, msg):
        # 将 ROS 图像转换为 OpenCV 格式
        self.current_frame = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        self.current_frame_msg = msg  # 保存原始消息，用于传递给 tracking 服务

    def command_callback(self, request, response):
        # 检查当前帧是否为空
        if self.current_frame is None:
            self.get_logger().warn("尚未收到摄像头图像，无法处理指令")
            response.success = False
            response.result_json = ''
            response.message = '尚未收到摄像头图像'
            return response
        
        #机器人进入抓取预备姿态
        self.get_logger().info("机器人进入抓取姿态")
        #执行抓取预备位姿
        preset_pose_msg = String()
        preset_pose_msg.data = "grasp_pose"
        self.preset_pose_pub.publish(preset_pose_msg)
        time.sleep(2)

        


        prompt = request.command
        self.get_logger().info(f"收到指令: {prompt}\n")

        #机器人进入抓取姿态
        self.get_logger().info("指令解析中...")
        time.sleep(1)

        # 将当前帧编码为 Base64
        _, buffer = cv2.imencode('.jpg', self.current_frame)
        img_base64 = base64.b64encode(buffer).decode("utf-8")

        # 调用 LLM
        start = time.time()
        #将图像转换为base64编码，然后传递给LLM
        result_text = self.bot.chat(prompt, img_base64)
        elapsed = time.time() - start
        self.get_logger().info(f"LLM 指令生成用时: {elapsed:.2f} 秒")

        # 解析结果
        result_dict = self.bot.json_loads(result_text)

        if result_dict is None:
            self.get_logger().warn("LLM 返回结果解析失败")
            response.success = False
            response.result_json = ''
            response.message = 'LLM 返回结果解析失败'
            return response

        result_json_str = json.dumps(result_dict, ensure_ascii=False)
        self.get_logger().info(f"解析结果: {result_json_str}")

        objs = result_dict.get("objs", {})
        self.get_logger().info(f"检测到的对象: {objs}")

        # 绘制可视化图像并发布
        debug_img = draw_bbox(self.current_frame, result_dict, prompt, None, 1000.0)

        # 交给显示线程弹窗显示（不在此回调里调用 imshow，避免无响应）
        with self._debug_img_lock:
            self._debug_img_to_show = debug_img.copy()

        #将图像转换为ROS Image消息，然后发布
        debug_msg = self.bridge.cv2_to_imgmsg(debug_img, encoding="bgr8")
        self.image_pub.publish(debug_msg)
        self.get_logger().info("已发布调试图像到 /vlm/debug_image")

        # 如果检测到对象，单次调用 tracking 服务，传入本批全部对象（服务端会先关掉上次全部追踪器再创建本次的）
        if objs and len(objs) > 0:
            self._start_tracking_batch(objs)
        # 先构造并返回 /vlm/task_command 的响应（让调用方尽快拿到 LLM 结果）
        response.success = True
        response.result_json = result_json_str
        response.message = ''

        # 然后在后台异步触发 ActionExecutor 的执行，不阻塞当前 service 回调
        self._call_action_executor_async(result_json_str)

        return response

    def _stop_tracking(self, session_id=None):
        """停止跟踪：若传入 session_id 则只停该会话，否则停止当前所有会话。"""
        if not self.tracking_stop_client.wait_for_service(timeout_sec=1.0):
            return False

        ids_to_stop = [session_id] if session_id else list(self.current_tracking_session_ids)
        if not ids_to_stop:
            return True

        all_ok = True
        for sid in ids_to_stop:
            request = StopTracking.Request()
            request.session_id = sid
            try:
                response = self.tracking_stop_client.call(request)
                if response.success:
                    self.get_logger().info(f"已停止跟踪: session_id={sid}")
                else:
                    self.get_logger().warn(f"停止跟踪失败 [{sid}]: {response.message}")
                    all_ok = False
            except Exception as e:
                self.get_logger().warn(f"停止跟踪时出错 [{sid}]: {e}")
                all_ok = False
            if sid in self.current_tracking_session_ids:
                self.current_tracking_session_ids.remove(sid)
        return all_ok

    def _call_action_executor_async(self, result_json_str: str):
        """异步调用 ActionExecutor Task Action，不阻塞 /vlm/task_command 的响应"""
        # 快速检查 ActionServer 是否就绪，避免长时间阻塞
        if not self.action_executor_client.server_is_ready():
            self.get_logger().warn("ActionExecutor ActionServer 当前不可用，跳过动作执行")
            return

        goal = ExecuteTaskSequence.Goal()
        goal.task_json = result_json_str

        self.get_logger().info("向 ActionExecutor 发送任务序列 Action goal...")

        send_goal_future = self.action_executor_client.send_goal_async(
            goal,
            feedback_callback=self._action_executor_feedback_callback,
        )

        def _goal_response_callback(fut):
            try:
                goal_handle = fut.result()
                if not goal_handle.accepted:
                    self.get_logger().warn("ActionExecutor 拒绝了任务执行请求")
                    return

                self.get_logger().info("ActionExecutor 接受了任务执行请求，等待结果...")
                result_future = goal_handle.get_result_async()

                def _result_callback(rfut):
                    try:
                        result = rfut.result().result
                        self.get_logger().info(
                            f"ActionExecutor 最终结果: success={result.success}, "
                            f"actions_executed={result.actions_executed}, "
                            f"error_message={result.error_message}"
                        )
                    except Exception as e:
                        self.get_logger().error(f"获取 ActionExecutor 结果时出错: {e}")

                result_future.add_done_callback(_result_callback)
            except Exception as e:
                self.get_logger().error(f"发送 ActionExecutor goal 时出错: {e}")

        send_goal_future.add_done_callback(_goal_response_callback)

    def _action_executor_feedback_callback(self, feedback_msg):
        """接收来自 ActionExecutor 的进度反馈"""
        fb = feedback_msg.feedback
        self.get_logger().info(
            f"[ActionExecutor 进度] {fb.current_index}/{fb.total} "
            f"action={fb.current_action_type} msg={fb.message}"
        )

    def _start_tracking_batch(self, objs):
        """单次调用 tracking 服务，传入本批全部对象；服务端会先关闭上次全部追踪器再创建本次的。"""
        if not self.tracking_start_client.wait_for_service(timeout_sec=2.0):
            self.get_logger().warn("Tracking 服务不可用，跳过自动启动跟踪")
            return
        if self.current_frame_msg is None:
            self.get_logger().warn("没有可用的帧，跳过启动跟踪")
            return

        h, w = self.current_frame.shape[:2]
        object_names = []
        bboxes_flat = []
        for obj_name, bbox_vlm in objs.items():
            x1_raw, y1_raw, x2_raw, y2_raw = bbox_vlm
            max_coord = max(bbox_vlm)
            if max_coord <= 1000:
                x1 = int(x1_raw * w / 1000.0)
                y1 = int(y1_raw * h / 1000.0)
                x2 = int(x2_raw * w / 1000.0)
                y2 = int(y2_raw * h / 1000.0)
            else:
                x1, y1, x2, y2 = [int(v) for v in bbox_vlm]
            object_names.append(obj_name)
            bboxes_flat.extend([float(x1), float(y1), float(x2 - x1), float(y2 - y1)])
            self.get_logger().info(f"[{obj_name}] 跟踪 bbox [x,y,w,h]: [{x1},{y1},{x2-x1},{y2-y1}]")

        request = StartTracking.Request()
        request.frame = self.current_frame_msg
        request.object_names = object_names
        request.bboxes = bboxes_flat

        self.get_logger().info(f"单次调用 tracking 服务，对象数: {len(object_names)}")
        future = self.tracking_start_client.call_async(request)

        def tracking_response_callback(fut):
            try:
                resp = fut.result()
                self.current_tracking_session_ids = list(resp.session_ids) if resp.session_ids else []
                if resp.success:
                    self.get_logger().info(
                        f"跟踪已启动: {len(self.current_tracking_session_ids)} 个对象, "
                        f"session_ids={self.current_tracking_session_ids}"
                    )
                else:
                    self.get_logger().warn(f"跟踪启动失败或部分失败: {resp.message}")
            except Exception as e:
                self.get_logger().error(f"调用跟踪服务时出错: {e}")
                self.current_tracking_session_ids = []

        future.add_done_callback(tracking_response_callback)

def main(args=None):
    rclpy.init(args=args)
    node = VlmRobotNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass
