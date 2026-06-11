import json
import uuid
import time

import zmq
import cv2
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge

from magpie_interfaces.srv import StartTracking, StopTracking
from magpie_interfaces.msg import TrackingResult


class RemoteTracker:
    """ZMQ client for remote pytracking server."""

    def __init__(self, address="tcp://192.168.50.90:5555", logger=None, timeout_ms=2000):
        self.context = zmq.Context()
        self.socket = self.context.socket(zmq.REQ)
        # 设置 ZMQ 超时时间，避免服务器无响应时整个节点卡死
        # 单位是毫秒，这里发送/接收都设置为 2000ms，可根据需要调整
        self.socket.setsockopt(zmq.RCVTIMEO, timeout_ms)
        self.socket.setsockopt(zmq.SNDTIMEO, timeout_ms)
        # 避免关闭时长时间阻塞
        self.socket.setsockopt(zmq.LINGER, 0)
        self.socket.connect(address)
        self.initialized = False
        self.session_id = str(uuid.uuid4())
        self._logger = logger

        self._log(f"连接到 {address}, timeout={timeout_ms}ms, Session ID: {self.session_id}")

    def _log(self, msg, level="info"):
        """统一通过 info 打印，避免 rclpy logger 频繁切换 severity 触发异常。

        level 参数仅保留在日志文本中方便区分：'[LEVEL] message'。
        """
        if self._logger:
            prefix = level.upper()
            self._logger.info(f"[{prefix}] {msg}")

    def _encode_frame(self, frame):
        _, buf = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
        return buf.tobytes()

    # 初始化跟踪器
    def init(self, frame, bbox):
        """Initialize tracker with frame and bbox [x, y, w, h] in pixel coords."""
        self._log(f"init: frame.shape={frame.shape}, bbox={bbox}")

        meta = {"cmd": "init", "bbox": list(bbox), "session_id": self.session_id}
        frame_bytes = self._encode_frame(frame)

        try:
            self.socket.send_multipart([json.dumps(meta).encode("utf-8"), frame_bytes])
            reply = self.socket.recv_json()
        except zmq.error.Again as e:
            # 发送或接收超时
            self._log(f"tracker init 超时: {e}", level="error")
            return False
        except Exception as e:
            self._log(f"tracker init 异常: {e}", level="error")
            return False

        if isinstance(reply, dict) and reply.get("status") == "ok":
            self.initialized = True
            self._log(f"tracker 初始化成功: {reply}")
            return True
        else:
            self._log(f"tracker 初始化失败: {reply}", level="error")
            return False

    # 更新跟踪器
    def update(self, frame):
        """Send frame for tracking update. Returns (success, bbox) where bbox is [x,y,w,h]."""
        if not self.initialized:
            raise RuntimeError("Tracker not initialized. Call init() first.")

        meta = {"cmd": "update", "session_id": self.session_id}
        frame_bytes = self._encode_frame(frame)
        try:
            self.socket.send_multipart([json.dumps(meta).encode("utf-8"), frame_bytes])
            reply = self.socket.recv_json()
        except zmq.error.Again as e:
            # 超时：认为本次跟踪失败，但不中断节点
            self._log(f"tracker update 超时: {e}", level="error")
            return False, None
        except Exception as e:
            self._log(f"tracker update 异常: {e}", level="error")
            return False, None

        if isinstance(reply, dict) and reply.get("status") == "ok":
            bbox = reply.get("bbox")
            if isinstance(bbox, (list, tuple)) and len(bbox) == 4:
                return True, list(bbox)
            else:
                self._log(f"bbox 格式错误: {bbox}", level="error")
                return False, None
        else:
            self._log(f"tracker update 收到非法回复: {reply}", level="error")
            return False, None

    def release(self):
        """Release remote tracker resources."""
        meta = {"cmd": "release", "session_id": self.session_id}
        try:
            self.socket.send_json(meta)
            reply = self.socket.recv_json()
        except zmq.error.Again as e:
            self._log(f"tracker release 超时: {e}", level="error")
            return False
        except Exception as e:
            self._log(f"tracker release 异常: {e}", level="error")
            return False

        if isinstance(reply, dict) and reply.get("status") == "ok":
            self.initialized = False
            self._log("tracker 已释放")
            return True
        else:
            self._log(f"tracker 释放失败, 回复: {reply}", level="error")
            return False

    def destroy(self):
        """Close ZMQ socket and context."""
        self.socket.close()
        self.context.term()


class TrackerServiceNode(Node):
    """ROS2 node that subscribes to camera images and provides tracking services.

    Subscribes to /camera/color/image_raw for frames.
    When /tracking/start is called with bbox (x, y, w, h) in pixel coords,
    it initializes the remote tracker and begins continuous tracking.
    """

    def __init__(self):
        super().__init__('tracker_service_node')

        # Parameters
        self.declare_parameter('tracker_address', 'tcp://192.168.1.90:5555')
        self.declare_parameter('update_rate', 30.0)
        self.declare_parameter('zmq_timeout_ms', 8000)
        self.declare_parameter('init_retry_count', 2)
        self.tracker_address = self.get_parameter('tracker_address').value
        update_rate = self.get_parameter('update_rate').value
        self.zmq_timeout_ms = int(self.get_parameter('zmq_timeout_ms').value)
        self.init_retry_count = max(1, int(self.get_parameter('init_retry_count').value))

        self.bridge = CvBridge()
        self.latest_frame = None
        # 支持多对象：session_id -> {'tracker': RemoteTracker, 'object_name': str}
        self._sessions = {}

        # Subscriber: camera image
        self.image_sub = self.create_subscription(
            Image,
            '/camera/color/image_raw',
            self._image_callback,
            1
        )

        # Services
        self.start_srv = self.create_service(
            StartTracking, '/tracking/start', self._start_callback
        )
        self.stop_srv = self.create_service(
            StopTracking, '/tracking/stop', self._stop_callback
        )

        # Publishers
        self.result_pub = self.create_publisher(TrackingResult, '/tracking/result', 10)
        self.debug_image_pub = self.create_publisher(Image, '/tracking/debug_image', 1)

        # Timer for tracking updates
        period = 1.0 / update_rate
        self.timer = self.create_timer(period, self._timer_callback)

        self.get_logger().info(
            f'TrackerServiceNode started, address={self.tracker_address}, rate={update_rate}Hz, '
            f'zmq_timeout_ms={self.zmq_timeout_ms}, init_retry_count={self.init_retry_count}'
        )

    def _image_callback(self, msg):
        self.latest_frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')


    def _start_callback(self, request, response):
        # 每次新调用先关闭上一次的全部追踪器，再为本批对象创建新追踪器
        self._release_all_sessions()

        if request.frame.width > 0 and request.frame.height > 0:
            try:
                frame = self.bridge.imgmsg_to_cv2(request.frame, desired_encoding='bgr8')
            except Exception as e:
                response.success = False
                response.session_ids = []
                response.message = f'Failed to decode frame: {e}'
                return response
        else:
            if self.latest_frame is None:
                response.success = False
                response.session_ids = []
                response.message = 'No camera frame available'
                return response
            frame = self.latest_frame

        names = list(request.object_names) if request.object_names else []
        bboxes_raw = list(request.bboxes) if request.bboxes else []
        n = len(names)
        if n == 0 or len(bboxes_raw) != 4 * n:
            response.success = False
            response.session_ids = []
            response.message = (
                f'object_names length ({n}) and bboxes length ({len(bboxes_raw)}) '
                f'must satisfy bboxes.length == 4 * object_names.length'
            )
            return response

        session_ids_out = []
        for i in range(n):
            obj_name = names[i]
            bbox_raw = bboxes_raw[4 * i : 4 * i + 4]
            bbox_pixel = [int(v) for v in bbox_raw]
            tracker = RemoteTracker(
                address=self.tracker_address,
                logger=self.get_logger(),
                timeout_ms=self.zmq_timeout_ms,
            )
            init_ok = False
            for attempt in range(1, self.init_retry_count + 1):
                if tracker.init(frame, bbox_pixel):
                    init_ok = True
                    break
                self.get_logger().warning(
                    f'Init remote tracker failed for {obj_name}, attempt {attempt}/{self.init_retry_count}'
                )
                # 服务端首次加载模型可能较慢，短暂等待后重试
                time.sleep(0.2)

            if not init_ok:
                self.get_logger().error(f'Failed to init remote tracker for {obj_name}')
                try:
                    tracker.release()
                    tracker.destroy()
                except Exception:
                    pass
                for sid, data in self._sessions.items():
                    try:
                        data['tracker'].release()
                        data['tracker'].destroy()
                    except Exception:
                        pass
                self._sessions.clear()
                response.success = False
                response.session_ids = list(session_ids_out)
                response.message = f'Partial failure at object {i} ({obj_name})'
                return response
            self._sessions[tracker.session_id] = {'tracker': tracker, 'object_name': obj_name}
            session_ids_out.append(tracker.session_id)

        self.get_logger().info(f'StartTracking: {n} object(s), session_ids={session_ids_out}')
        response.success = True
        response.session_ids = session_ids_out
        response.message = 'Tracking started'
        return response

    def _release_all_sessions(self):
        for sid, data in list(self._sessions.items()):
            try:
                data['tracker'].release()
                data['tracker'].destroy()
            except Exception as e:
                self.get_logger().warning(f'Error releasing tracker {sid}: {e}')
        self._sessions.clear()

    def _stop_callback(self, request, response):
        if not self._sessions:
            response.success = True
            response.message = 'No active tracking session'
            return response

        sid = (request.session_id or '').strip()
        if sid and sid in self._sessions:
            data = self._sessions.pop(sid)
            try:
                data['tracker'].release()
                data['tracker'].destroy()
            except Exception as e:
                self.get_logger().warning(f'Error releasing tracker {sid}: {e}')
            response.success = True
            response.message = f'Tracking stopped: session={sid}'
        elif sid:
            response.success = True
            response.message = f'Session {sid} not found'
        else:
            self._release_all_sessions()
            response.success = True
            response.message = 'All tracking sessions stopped'
        return response

    def _timer_callback(self):
        if self.latest_frame is None:
            return

        debug_frame = None
        if self.debug_image_pub.get_subscription_count() > 0:
            debug_frame = self.latest_frame.copy()
        base_stamp = self.get_clock().now().to_msg()

        if self._sessions:
            for idx, (session_id, data) in enumerate(list(self._sessions.items())):
                tracker = data['tracker']
                object_name = data['object_name']
                try:
                    success, bbox = tracker.update(self.latest_frame)
                except Exception as e:
                    self.get_logger().error(f'Tracker update error [{session_id}]: {e}')
                    success, bbox = False, None

                msg = TrackingResult()
                msg.header.stamp.sec = base_stamp.sec
                msg.header.stamp.nanosec = base_stamp.nanosec + idx
                msg.session_id = session_id
                msg.object_name = object_name
                msg.tracking_success = success
                if success and bbox is not None:
                    x, y, w, h = [int(v) for v in bbox]
                    msg.bbox.center.position.x = float(x + w / 2.0)
                    msg.bbox.center.position.y = float(y + h / 2.0)
                    msg.bbox.center.theta = 0.0
                    msg.bbox.size_x = float(w)
                    msg.bbox.size_y = float(h)
                    if debug_frame is not None:
                        cv2.rectangle(debug_frame, (x, y), (x + w, y + h), (0, 255, 0), 2)
                        cv2.putText(debug_frame, object_name or 'tracking', (x, y - 8),
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
                else:
                    msg.bbox.center.position.x = 0.0
                    msg.bbox.center.position.y = 0.0
                    msg.bbox.center.theta = 0.0
                    msg.bbox.size_x = 0.0
                    msg.bbox.size_y = 0.0
                    if debug_frame is not None:
                        cv2.putText(debug_frame, f'{object_name}:lost', (10, 30 + idx * 22),
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 2)
                self.result_pub.publish(msg)

        if debug_frame is not None:
            debug_msg = self.bridge.cv2_to_imgmsg(debug_frame, encoding='bgr8')
            debug_msg.header.stamp = base_stamp
            self.debug_image_pub.publish(debug_msg)


def main(args=None):
    rclpy.init(args=args)
    node = TrackerServiceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._release_all_sessions()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
