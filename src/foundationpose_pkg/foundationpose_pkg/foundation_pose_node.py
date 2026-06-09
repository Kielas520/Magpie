import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import Pose, PoseStamped, TransformStamped
from cv_bridge import CvBridge, CvBridgeError
from message_filters import ApproximateTimeSynchronizer, Subscriber
from tf2_ros import TransformBroadcaster
from pathlib import Path

from ament_index_python.packages import get_package_share_directory

from foundationpose_pkg.foundation_pose_bridge import FoundationPoseBridge

def rotmat_to_quaternion(R: np.ndarray) -> tuple[float, float, float, float]:
    """Rotation matrix (3x3) to quaternion x,y,z,w (geometry_msgs)."""
    R = np.asarray(R, dtype=np.float64)
    tr = float(np.trace(R))
    if tr > 0.0:
        S = np.sqrt(tr + 1.0) * 2.0
        qw = 0.25 * S
        qx = (R[2, 1] - R[1, 2]) / S
        qy = (R[0, 2] - R[2, 0]) / S
        qz = (R[1, 0] - R[0, 1]) / S
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        S = np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2.0
        qw = (R[2, 1] - R[1, 2]) / S
        qx = 0.25 * S
        qy = (R[0, 1] + R[1, 0]) / S
        qz = (R[0, 2] + R[2, 0]) / S
    elif R[1, 1] > R[2, 2]:
        S = np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2.0
        qw = (R[0, 2] - R[2, 0]) / S
        qx = (R[0, 1] + R[1, 0]) / S
        qy = 0.25 * S
        qz = (R[1, 2] + R[2, 1]) / S
    else:
        S = np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2.0
        qw = (R[1, 0] - R[0, 1]) / S
        qx = (R[0, 2] + R[2, 0]) / S
        qy = (R[1, 2] + R[2, 1]) / S
        qz = 0.25 * S
    n = float(np.sqrt(qx * qx + qy * qy + qz * qz + qw * qw))
    if n > 0.0:
        qx, qy, qz, qw = qx / n, qy / n, qz / n, qw / n
    return float(qx), float(qy), float(qz), float(qw)


def pose16_to_msg(pose16: tuple[float, ...]) -> Pose:
    T = np.array(pose16, dtype=np.float64).reshape(4, 4)
    t = T[:3, 3]
    R = T[:3, :3]
    qx, qy, qz, qw = rotmat_to_quaternion(R)
    p = Pose()
    p.position.x = float(t[0])
    p.position.y = float(t[1])
    p.position.z = float(t[2])
    p.orientation.x = qx
    p.orientation.y = qy
    p.orientation.z = qz
    p.orientation.w = qw
    return p


def resolve_mesh_path(mesh_path: str) -> Path:
    raw = Path(mesh_path).expanduser()
    if raw.is_absolute():
        if raw.is_file():
            return raw.resolve()
        raise FileNotFoundError(f"mesh 不存在（绝对路径）: {raw}")

    try:
        share = Path(get_package_share_directory("foundationpose_pkg")) / "meshes" / mesh_path
    except LookupError as exc:
        raise FileNotFoundError(
            f"无法解析包 share 目录，且 mesh_path 为相对路径: {mesh_path}"
        ) from exc

    if share.is_file():
        return share.resolve()

    cwd_candidate = Path(mesh_path)
    if cwd_candidate.is_file():
        return cwd_candidate.resolve()

    raise FileNotFoundError(
        f"mesh 未找到: 尝试 share/meshes/{mesh_path} -> {share}；请放置 .obj 到 "
        "foundationpose_pkg/meshes/ 或使用绝对路径。"
    )


class FoundationPoseNode(Node):
    def __init__(self) -> None:
        super().__init__("foundation_pose_node")

        self.declare_parameter("zmq_push_addr", "tcp://127.0.0.1:5555")
        self.declare_parameter("zmq_sub_addr", "tcp://127.0.0.1:5556")
        self.declare_parameter("zmq_timeout_ms", 5000)
        self.declare_parameter("text_prompt", "")
        self.declare_parameter("mesh_path", "")

        self.declare_parameter("color_topic", "/camera/color/image_raw")
        self.declare_parameter("depth_topic", "/camera/depth/image_raw")
        self.declare_parameter("camera_info_topic", "/camera/color/camera_info")

        self.declare_parameter("sync_queue_size", 10)
        self.declare_parameter("sync_slop_sec", 0.05)

        self.declare_parameter("depth_scale_to_mm", 1000.0)
        self.declare_parameter("depth_max_mm", 65535.0)

        self.declare_parameter("pose_topic", "/foundation_pose/pose")
        self.declare_parameter("pose_frame_id", "camera_link")

        self.declare_parameter("publish_tf", False)
        self.declare_parameter("object_frame_id", "foundation_pose_object")

        self.declare_parameter("max_update_rate_hz", 0.0)

        self._zmq_push_addr = self.get_parameter("zmq_push_addr").get_parameter_value().string_value
        self._zmq_sub_addr = self.get_parameter("zmq_sub_addr").get_parameter_value().string_value
        self._zmq_timeout_ms = int(self.get_parameter("zmq_timeout_ms").get_parameter_value().integer_value)
        if self._zmq_timeout_ms <= 0:
            self._zmq_timeout_ms = 5000

        self._text_prompt = self.get_parameter("text_prompt").get_parameter_value().string_value
        self._mesh_path_param = self.get_parameter("mesh_path").get_parameter_value().string_value

        self._depth_scale_to_mm = (
            self.get_parameter("depth_scale_to_mm").get_parameter_value().double_value
        )
        self._depth_max_mm = self.get_parameter("depth_max_mm").get_parameter_value().double_value

        self._pose_topic = self.get_parameter("pose_topic").get_parameter_value().string_value
        self._pose_frame_id = self.get_parameter("pose_frame_id").get_parameter_value().string_value
        self._publish_tf = self.get_parameter("publish_tf").get_parameter_value().bool_value
        self._object_frame_id = (
            self.get_parameter("object_frame_id").get_parameter_value().string_value
        )

        max_hz = self.get_parameter("max_update_rate_hz").get_parameter_value().double_value
        self._min_update_period_ns = int(1e9 / max_hz) if max_hz > 0.0 else 0
        self._last_proc_time = self.get_clock().now() - Duration(seconds=1.0)

        self._bridge = CvBridge()
        self._cam_k: np.ndarray | None = None
        self._mesh_resolved: Path | None = None
        self._init_done = False
        self._last_error_msg = ""
        self._error_log_counter = 0

        self._client = FoundationPoseBridge(
            self._zmq_push_addr,
            self._zmq_sub_addr
        )
        self._client.start()
        self.get_logger().info(
            f"ZMQ FoundationPose client: push={self._zmq_push_addr}, sub={self._zmq_sub_addr}"
        )

        try:
            self._mesh_resolved = resolve_mesh_path(self._mesh_path_param)
        except FileNotFoundError as exc:
            self.get_logger().error(str(exc))

        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        color_topic = self.get_parameter("color_topic").get_parameter_value().string_value
        depth_topic = self.get_parameter("depth_topic").get_parameter_value().string_value
        cam_info_topic = self.get_parameter("camera_info_topic").get_parameter_value().string_value

        queue_size = int(self.get_parameter("sync_queue_size").get_parameter_value().integer_value)
        if queue_size < 2:
            queue_size = 2
        slop = float(self.get_parameter("sync_slop_sec").get_parameter_value().double_value)

        self._info_sub = self.create_subscription(
            CameraInfo,
            cam_info_topic,
            self._on_camera_info,
            qos,
        )

        color_sub = Subscriber(self, Image, color_topic, qos)
        depth_sub = Subscriber(self, Image, depth_topic, qos)
        self._sync = ApproximateTimeSynchronizer([color_sub, depth_sub], queue_size, slop)
        self._sync.registerCallback(self._on_sync_rgbd)

        self._pose_pub = self.create_publisher(PoseStamped, self._pose_topic, 10)
        self._tf_broadcaster: TransformBroadcaster | None = None
        if self._publish_tf:
            self._tf_broadcaster = TransformBroadcaster(self)

        if not self._text_prompt:
            self.get_logger().warning("参数 text_prompt 为空，init 将失败直到你设置有效提示词。")

    def destroy_node(self) -> bool:
        self._cleanup_client()
        return super().destroy_node()

    def _cleanup_client(self) -> None:
        try:
            self._client.send_reset("shutdown", "object", self._cam_k)
        except Exception as exc:
            self.get_logger().warning(f"释放会话异常: {exc}")
        try:
            self._client.close()
        except Exception:
            pass

    def _on_camera_info(self, msg: CameraInfo) -> None:
        if self._cam_k is not None:
            return
        k = np.array(msg.k, dtype=np.float64).reshape(3, 3)
        self._cam_k = k
        self.get_logger().info(f"已缓存 camera K (from {msg.header.frame_id})")

    def _depth_to_uint16(self, cv_depth: np.ndarray, encoding: str) -> np.ndarray:
        enc = encoding.lower()
        if enc in ("16uc1", "mono16"):
            return np.ascontiguousarray(cv_depth.astype(np.uint16))
        if enc == "32fc1":
            mm = cv_depth.astype(np.float64) * float(self._depth_scale_to_mm)
            mm = np.clip(mm, 0.0, float(self._depth_max_mm))
            return np.ascontiguousarray(mm.astype(np.uint16))
        raise ValueError(f"不支持的深度编码: {encoding}（支持 16UC1/mono16、32FC1）")

    def _log_throttled_error(self, msg: str) -> None:
        if msg == self._last_error_msg:
            self._error_log_counter += 1
            if self._error_log_counter % 30 != 0:
                return
        else:
            self._last_error_msg = msg
            self._error_log_counter = 0
        self.get_logger().warning(msg)

    def _on_sync_rgbd(self, color_msg: Image, depth_msg: Image) -> None:
        if self._min_update_period_ns > 0:
            now = self.get_clock().now()
            if (now - self._last_proc_time).nanoseconds < self._min_update_period_ns:
                return
            self._last_proc_time = now

        if self._cam_k is None:
            self._log_throttled_error("等待 CameraInfo 以获取 cam_K…")
            return

        if self._mesh_resolved is None:
            try:
                self._mesh_resolved = resolve_mesh_path(self._mesh_path_param)
            except FileNotFoundError as exc:
                self._log_throttled_error(str(exc))
                return

        if not self._text_prompt:
            self._log_throttled_error("text_prompt 未设置，无法 init")
            return

        try:
            color_cv = self._bridge.imgmsg_to_cv2(color_msg, desired_encoding="bgr8")
        except CvBridgeError as exc:
            self._log_throttled_error(f"彩色图转换失败: {exc}")
            return

        try:
            depth_cv = self._bridge.imgmsg_to_cv2(depth_msg, desired_encoding=depth_msg.encoding)
        except CvBridgeError as exc:
            self._log_throttled_error(f"深度图转换失败: {exc}")
            return

        try:
            depth_u16 = self._depth_to_uint16(depth_cv, depth_msg.encoding)
        except ValueError as exc:
            self._log_throttled_error(str(exc))
            return

        if color_cv.shape[0] != depth_u16.shape[0] or color_cv.shape[1] != depth_u16.shape[1]:
            self._log_throttled_error(
                f"彩色与深度分辨率不一致: color {color_cv.shape[:2]} vs depth {depth_u16.shape[:2]}"
            )
            return

        jpeg_bytes = cv2.imencode('.jpg', color_cv, [cv2.IMWRITE_JPEG_QUALITY, 80])[1].tobytes()
        depth_raw = depth_u16.tobytes()
        frame_id = str(color_msg.header.stamp.sec) + "_" + str(color_msg.header.stamp.nanosec)

        if not self._init_done:
            self._client.send_register(frame_id, "object", self._cam_k, jpeg_bytes, depth_raw, bbox=None)
            res = self._client.receive(timeout_ms=self._zmq_timeout_ms)
            if res and res.get("status") == "ok":
                self._init_done = True
                self.get_logger().info("FoundationPose init 成功")
                self._last_error_msg = ""
            else:
                msg = res.get("msg", str(res)) if isinstance(res, dict) else str(res)
                self._log_throttled_error(f"FoundationPose init 失败: {msg}")
            return

        self._client.send_track(frame_id, "object", self._cam_k, jpeg_bytes, depth_raw)
        res = self._client.receive(timeout_ms=self._zmq_timeout_ms)
        if not res or res.get("status") != "ok" or "pose" not in res:
            msg = res.get("msg", str(res)) if isinstance(res, dict) else str(res)
            self._log_throttled_error(f"FoundationPose update 失败: {msg}")
            return
        pose16 = res["pose"]

        pose = pose16_to_msg(pose16)
        stamp = self.get_clock().now().to_msg()
        out = PoseStamped()
        out.header.stamp = stamp
        out.header.frame_id = self._pose_frame_id
        out.pose = pose
        self._pose_pub.publish(out)

        if self._tf_broadcaster is not None:
            t = TransformStamped()
            t.header.stamp = stamp
            t.header.frame_id = self._pose_frame_id
            t.child_frame_id = self._object_frame_id
            t.transform.translation.x = pose.position.x
            t.transform.translation.y = pose.position.y
            t.transform.translation.z = pose.position.z
            t.transform.rotation = pose.orientation
            self._tf_broadcaster.sendTransform(t)


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = FoundationPoseNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
