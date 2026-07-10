import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup
from sensor_msgs.msg import Image
from std_msgs.msg import String
from cv_bridge import CvBridge
from magpie_interfaces.srv import VlmCommand, InitFoundationPose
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
        # 动作执行器改为 Topic（fire-and-forget）
        self.executor_task_pub = self.create_publisher(
            String, '/executor/task_json', 10)
        self.executor_state_sub = self.create_subscription(
            String, '/executor/state', self._on_executor_state, 10)

        # 4. 发布处理后的图像（可视化）
        self.image_pub = self.create_publisher(Image, '/vlm/debug_image', 10)
        self.preset_pose_pub = self.create_publisher(String, '/preset_pose', 10)

        # 5. 创建 foundation_pose 初始化服务客户端
        self.fp_init_client = self.create_client(
            InitFoundationPose, '/foundation_pose/init', callback_group=self.srv_callback_group)

        self.current_frame = None
        self.current_frame_msg = None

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
        if hasattr(self, 'bot') and self.bot is not None:
            try:
                self.bot.close()
            except Exception:
                pass
        return super().destroy_node(*args, **kwargs)

    def image_callback(self, msg):
        # 将 ROS 图像转换为 OpenCV 格式
        self.current_frame = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        self.current_frame_msg = msg  # 保存原始消息，用于传递给 tracking 服务

    def command_callback(self, request, response):
        # 检查当前帧是否为空
        if self.current_frame is None:
            self.get_logger().warning("尚未收到摄像头图像，无法处理指令")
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

        prompt = request.command
        self.get_logger().info(f"收到指令: {prompt}\n")

        #机器人进入抓取姿态
        self.get_logger().info("指令解析中...")

        # 将当前帧编码为 Base64
        _, buffer = cv2.imencode('.jpg', self.current_frame)
        img_base64 = base64.b64encode(buffer).decode("utf-8")

        # 调用 LLM
        start = time.time()
        #将图像转换为base64编码，然后传递给LLM
        result_text = self.bot.chat(prompt, img_base64, json_mode=True)
        elapsed = time.time() - start
        self.get_logger().info(f"LLM 指令生成用时: {elapsed:.2f} 秒")

        # 解析结果
        result_dict = self.bot.json_loads(result_text)

        if result_dict is None:
            self.get_logger().warning("LLM 返回结果解析失败")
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

        response.success = True
        response.result_json = result_json_str
        response.message = ''

        if objs and len(objs) > 0:
            self._init_foundation_pose_async(objs, result_json_str)
        else:
            self.executor_task_pub.publish(String(data=result_json_str))
            self.get_logger().info("已发送任务到 /executor/task_json")

        return response

    def _on_executor_state(self, msg: String):
        self.get_logger().info(f'[Executor 状态] {msg.data}')

    def _init_foundation_pose_async(self, objs, task_json_str):
        if not self.fp_init_client.wait_for_service(timeout_sec=2.0):
            self.get_logger().warning("FoundationPose init 服务不可用, 直接发送任务")
            self.executor_task_pub.publish(String(data=task_json_str))
            self.get_logger().info("已发送任务到 /executor/task_json")
            return
        if self.current_frame_msg is None:
            self.get_logger().warning("没有可用帧, 直接发送任务")
            self.executor_task_pub.publish(String(data=task_json_str))
            self.get_logger().info("已发送任务到 /executor/task_json")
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

            bw, bh = x2 - x1, y2 - y1
            min_size = 48
            if bw < min_size:
                cx = x1 + bw // 2
                x1 = max(0, cx - min_size // 2)
                x2 = min(w, cx + min_size // 2)
            if bh < min_size:
                cy = y1 + bh // 2
                y1 = max(0, cy - min_size // 2)
                y2 = min(h, cy + min_size // 2)

            object_names.append(obj_name)
            bboxes_flat.extend([float(x1), float(y1), float(x2 - x1), float(y2 - y1)])

        request = InitFoundationPose.Request()
        request.frame = self.current_frame_msg
        request.object_names = object_names
        request.bboxes_xywh = bboxes_flat
        request.mesh_paths = [""] * len(object_names)

        self.get_logger().info(f"发起 FoundationPose 初始化: {len(object_names)} 对象")
        future = self.fp_init_client.call_async(request)
        future.add_done_callback(lambda fut: self._on_fp_init_done(fut, task_json_str))

    def _on_fp_init_done(self, future, task_json_str):
        try:
            resp = future.result()
            if resp is not None and resp.success:
                self.get_logger().info(f"FoundationPose init OK: {resp.message}")
            else:
                msg = resp.message if resp is not None else "unknown"
                self.get_logger().warning(f"FoundationPose init failed: {msg}")
        except Exception as e:
            self.get_logger().warning(f"FoundationPose init error: {e}")
        self.executor_task_pub.publish(String(data=task_json_str))
        self.get_logger().info("已发送任务到 /executor/task_json")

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
