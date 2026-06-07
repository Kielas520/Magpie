import os
import sys

_PKG_DIR = os.path.dirname(os.path.abspath(__file__))
for _sub in ["models", "utils", "dataset", ""]:
    _p = os.path.join(_PKG_DIR, _sub)
    if os.path.isdir(_p) and _p not in sys.path:
        sys.path.insert(0, _p)

import threading

import numpy as np
import torch
import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from rclpy.time import Time
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from rclpy.callback_groups import ReentrantCallbackGroup
import message_filters

from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PoseStamped, Pose, Quaternion
from std_msgs.msg import Header
from magpie_interfaces.msg import GraspCandidate, GraspCandidateArray
from magpie_interfaces.srv import DetectGrasps

import tf2_ros
import tf2_geometry_msgs

from cv_bridge import CvBridge
from graspnet import GraspNet, pred_decode
from collision_detector import ModelFreeCollisionDetector
from data_utils import CameraInfo as GNCameraInfo, create_point_cloud_from_depth_image
from graspnetAPI import GraspGroup


def quaternion_from_rotation_matrix(R):
    """将 3x3 旋转矩阵转为四元数 [x, y, z, w]"""
    m00, m01, m02 = R[0, 0], R[0, 1], R[0, 2]
    m10, m11, m12 = R[1, 0], R[1, 1], R[1, 2]
    m20, m21, m22 = R[2, 0], R[2, 1], R[2, 2]
    trace = m00 + m11 + m22
    if trace > 0:
        s = 0.5 / np.sqrt(trace + 1.0)
        w = 0.25 / s
        x = (m21 - m12) * s
        y = (m02 - m20) * s
        z = (m10 - m01) * s
    elif m00 > m11 and m00 > m22:
        s = 2.0 * np.sqrt(1.0 + m00 - m11 - m22)
        w = (m21 - m12) / s
        x = 0.25 * s
        y = (m01 + m10) / s
        z = (m02 + m20) / s
    elif m11 > m22:
        s = 2.0 * np.sqrt(1.0 + m11 - m00 - m22)
        w = (m02 - m20) / s
        x = (m01 + m10) / s
        y = 0.25 * s
        z = (m12 + m21) / s
    else:
        s = 2.0 * np.sqrt(1.0 + m22 - m00 - m11)
        w = (m10 - m01) / s
        x = (m02 + m20) / s
        y = (m12 + m21) / s
        z = 0.25 * s
    return [float(x), float(y), float(z), float(w)]


def rotation_matrix_from_quaternion(qx, qy, qz, qw):
    """将四元数转为 3x3 旋转矩阵（与上互为逆运算）。"""
    R = np.zeros((3, 3), dtype=np.float64)
    R[0, 0] = 1 - 2*qy*qy - 2*qz*qz
    R[0, 1] = 2*qx*qy - 2*qz*qw
    R[0, 2] = 2*qx*qz + 2*qy*qw
    R[1, 0] = 2*qx*qy + 2*qz*qw
    R[1, 1] = 1 - 2*qx*qx - 2*qz*qz
    R[1, 2] = 2*qy*qz - 2*qx*qw
    R[2, 0] = 2*qx*qz - 2*qy*qw
    R[2, 1] = 2*qy*qz + 2*qx*qw
    R[2, 2] = 1 - 2*qx*qx - 2*qy*qy
    return R


class GraspNetNode(Node):
    """GraspNet-1Billion 抓取检测节点。

    数据流：
    1) 订阅 /camera/color/image_raw（彩色图）、/camera/depth/image_raw（深度图）
    2) 从 /camera/depth/camera_info 获取相机内参
    3) 深度图 → 点云（相机坐标系）→ 随机采样 → GraspNet 推理
    4) 抓取位姿从相机坐标系 → base_link（TF2 变换）
    5) 发布 GraspCandidateArray 到 /graspnet/grasps
    6) 发布调试可视化图到 /graspnet/debug_image
    7) 提供 /graspnet/detect 服务（按需触发）
    """

    def __init__(self) -> None:
        super().__init__("graspnet_node")

        # ── Parameters ────────────────────────────────────────────────
        self.declare_parameter("checkpoint_path", "")
        self.declare_parameter("num_point", 20000)
        self.declare_parameter("num_view", 300)
        self.declare_parameter("collision_thresh", 0.0)
        self.declare_parameter("voxel_size", 0.01)
        self.declare_parameter("topk", 10)
        self.declare_parameter("roi_x1", 0)
        self.declare_parameter("roi_y1", 0)
        self.declare_parameter("roi_x2", 0)
        self.declare_parameter("roi_y2", 0)
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("camera_frame", "camera_base")
        self.declare_parameter("publish_debug_image", False)
        self.declare_parameter("depth_min", 0.1)
        self.declare_parameter("depth_max", 3.0)
        self.declare_parameter("inference_every_n_frames", 1)
        self.declare_parameter("enable_o3d_vis", False)
        self.declare_parameter("o3d_topk", 10)

        self._checkpoint_path = (
            self.get_parameter("checkpoint_path").get_parameter_value().string_value
        )
        self._num_point = (
            self.get_parameter("num_point").get_parameter_value().integer_value
        )
        self._num_view = (
            self.get_parameter("num_view").get_parameter_value().integer_value
        )
        self._collision_thresh = (
            self.get_parameter("collision_thresh").get_parameter_value().double_value
        )
        self._voxel_size = (
            self.get_parameter("voxel_size").get_parameter_value().double_value
        )
        self._topk = (
            self.get_parameter("topk").get_parameter_value().integer_value
        )
        self._roi_x1 = (
            self.get_parameter("roi_x1").get_parameter_value().integer_value
        )
        self._roi_y1 = (
            self.get_parameter("roi_y1").get_parameter_value().integer_value
        )
        self._roi_x2 = (
            self.get_parameter("roi_x2").get_parameter_value().integer_value
        )
        self._roi_y2 = (
            self.get_parameter("roi_y2").get_parameter_value().integer_value
        )
        self._base_frame = (
            self.get_parameter("base_frame").get_parameter_value().string_value
        )
        self._camera_frame_param = (
            self.get_parameter("camera_frame").get_parameter_value().string_value
        )
        self._publish_debug_image = (
            self.get_parameter("publish_debug_image").get_parameter_value().bool_value
        )
        self._depth_min = (
            self.get_parameter("depth_min").get_parameter_value().double_value
        )
        self._depth_max = (
            self.get_parameter("depth_max").get_parameter_value().double_value
        )
        self._inference_interval = (
            self.get_parameter("inference_every_n_frames").get_parameter_value().integer_value
        )
        self._enable_o3d_vis = (
            self.get_parameter("enable_o3d_vis").get_parameter_value().bool_value
        )
        self._o3d_topk = (
            self.get_parameter("o3d_topk").get_parameter_value().integer_value
        )

        # ── Model loading ──────────────────────────────────────────────
        self._net = None
        self._device = torch.device("cuda:0" if torch.cuda.is_available() else "cpu")
        self._load_model()

        # ── Camera intrinsics ──────────────────────────────────────────
        self._camera_frame_from_depth = None
        self._fx = None
        self._fy = None
        self._cx = None
        self._cy = None
        self._camera_intrinsics_initialized = False

        # ── TF2 ────────────────────────────────────────────────────────
        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)

        # ── CvBridge ───────────────────────────────────────────────────
        self._bridge = CvBridge()

        # ── Latest data cache ──────────────────────────────────────────
        self._latest_color = None
        self._latest_depth = None
        self._frame_count = 0

        # ── Subscribers (BEST_EFFORT for Kinect depth) ─────────────────
        depth_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )
        color_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )
        self._color_sub = message_filters.Subscriber(
            self, Image, "/camera/color/image_raw", qos_profile=color_qos
        )
        self._depth_sub = message_filters.Subscriber(
            self, Image, "/camera/depth/image_raw", qos_profile=depth_qos
        )
        self._ts = message_filters.ApproximateTimeSynchronizer(
            [self._color_sub, self._depth_sub], queue_size=5, slop=0.1
        )
        self._ts.registerCallback(self._on_sync_data)

        self._camera_info_sub = self.create_subscription(
            CameraInfo,
            "/camera/depth/camera_info",
            self._on_camera_info,
            depth_qos,
        )

        # ── Publishers ─────────────────────────────────────────────────
        self._grasp_pub = self.create_publisher(
            GraspCandidateArray, "/graspnet/grasps", 5
        )
        if self._publish_debug_image:
            self._debug_pub = self.create_publisher(Image, "/graspnet/debug_image", 10)
        else:
            self._debug_pub = None

        # ── Service ────────────────────────────────────────────────────
        self._srv_cb_group = ReentrantCallbackGroup()
        self._detect_srv = self.create_service(
            DetectGrasps,
            "/graspnet/detect",
            self._on_detect,
            callback_group=self._srv_cb_group,
        )

        # ── Open3D visualization ─────────────────────────────────────
        self._o3d_vis = None
        self._o3d_thread = None
        self._o3d_lock = threading.Lock()
        self._o3d_new_data = threading.Event()
        self._o3d_points_cam = None
        self._o3d_colors_cam = None
        self._o3d_grasps_cam = None
        if self._enable_o3d_vis:
            self._start_o3d_vis()

        self.get_logger().info(
            f"graspnet_node started. device={self._device}, "
            f"checkpoint={os.path.basename(self._checkpoint_path) if self._checkpoint_path else 'NONE'}"
            f", o3d_vis={self._enable_o3d_vis}"
        )

    # ── Model ──────────────────────────────────────────────────────────

    def _load_model(self):
        if not self._checkpoint_path or not os.path.exists(self._checkpoint_path):
            self.get_logger().warn(
                f"Checkpoint not found: '{self._checkpoint_path}'. "
                "GraspNet model NOT loaded. Set checkpoint_path parameter."
            )
            return
        self._net = GraspNet(
            input_feature_dim=0,
            num_view=self._num_view,
            num_angle=12,
            num_depth=4,
            cylinder_radius=0.05,
            hmin=-0.02,
            hmax_list=[0.01, 0.02, 0.03, 0.04],
            is_training=False,
        )
        self._net.to(self._device)
        checkpoint = torch.load(self._checkpoint_path, map_location=self._device)
        self._net.load_state_dict(checkpoint["model_state_dict"])
        self._net.eval()
        self.get_logger().info(
            f"Loaded checkpoint {self._checkpoint_path} (epoch: {checkpoint.get('epoch', '?')})"
        )

    # ── Callbacks ──────────────────────────────────────────────────────

    def _on_camera_info(self, msg: CameraInfo) -> None:
        if not self._camera_intrinsics_initialized:
            self._camera_frame_from_depth = msg.header.frame_id
            self._fx = float(msg.k[0])
            self._fy = float(msg.k[4])
            self._cx = float(msg.k[2])
            self._cy = float(msg.k[5])
            self._camera_intrinsics_initialized = True
            self.get_logger().info(
                f"Camera intrinsics: fx={self._fx:.1f} fy={self._fy:.1f} "
                f"cx={self._cx:.1f} cy={self._cy:.1f} frame={self._camera_frame_from_depth}"
            )

    def _on_sync_data(self, color_msg: Image, depth_msg: Image) -> None:
        if self._net is None:
            return
        if not self._camera_intrinsics_initialized:
            self.get_logger().warn(
                "Camera intrinsics not yet received, skipping frame",
                throttle_duration_sec=5.0,
            )
            return

        self._latest_color = color_msg
        self._latest_depth = depth_msg
        self._frame_count += 1
        if self._frame_count % self._inference_interval != 0:
            return

        try:
            color_enc = color_msg.encoding
            if color_enc in ("bgra8", "bgra", "BGRA8", "rgb8", "rgb", "RGB8"):
                color_bgr = self._bridge.imgmsg_to_cv2(
                    color_msg, desired_encoding="bgr8"
                )
                color_rgb = color_bgr[:, :, ::-1].astype(np.float32) / 255.0
            elif color_enc in ("16UC1", "mono16", "32FC1"):
                if color_enc == "32FC1":
                    gray = self._bridge.imgmsg_to_cv2(color_msg, desired_encoding="passthrough")
                    gray = (gray / gray.max() * 255).clip(0, 255).astype(np.uint8) if gray.max() > 0 else gray
                else:
                    gray = self._bridge.imgmsg_to_cv2(color_msg, desired_encoding="mono16")
                gray_f = gray.astype(np.float32) / 255.0
                color_rgb = np.stack([gray_f, gray_f, gray_f], axis=-1)
                color_bgr = (gray_f * 255).astype(np.uint8)
                color_bgr = np.stack([color_bgr, color_bgr, color_bgr], axis=-1)
                if not hasattr(self, "_enc_warn_depth"):
                    self.get_logger().warn(
                        f"Color topic encoding is '{color_enc}' (depth-like); "
                        "Kinect may need -p depth_unit:=32FC1. "
                        "Proceeding with grayscale."
                    )
                    self._enc_warn_depth = True
            else:
                self.get_logger().error(
                    f"Unexpected color encoding: '{color_enc}'", throttle_duration_sec=5.0
                )
                return

            depth_enc = depth_msg.encoding
            if depth_enc in ("16UC1", "mono16"):
                depth_cv = self._bridge.imgmsg_to_cv2(depth_msg, desired_encoding="mono16")
                depth_scale = 1000.0
            elif depth_enc in ("32FC1",):
                depth_cv = self._bridge.imgmsg_to_cv2(depth_msg, desired_encoding="passthrough")
                depth_scale = 1.0
            else:
                self.get_logger().error(
                    f"Unexpected depth encoding: '{depth_enc}' from {depth_msg.header.frame_id}"
                )
                return
        except Exception as exc:
            self.get_logger().error(f"Image conversion failed: {exc}")
            return

        h, w = depth_cv.shape
        camera = GNCameraInfo(w, h, float(self._fx), float(self._fy),
                              float(self._cx), float(self._cy), depth_scale)

        try:
            cloud = create_point_cloud_from_depth_image(depth_cv, camera, organized=True)

            mask = (depth_cv > 0) & (depth_cv / depth_scale > self._depth_min) & (depth_cv / depth_scale < self._depth_max)
            if self._roi_x2 > self._roi_x1 and self._roi_y2 > self._roi_y1:
                roi_mask = np.zeros_like(mask, dtype=bool)
                x1 = max(0, min(self._roi_x1, w - 1))
                x2 = max(0, min(self._roi_x2, w))
                y1 = max(0, min(self._roi_y1, h - 1))
                y2 = max(0, min(self._roi_y2, h))
                roi_mask[y1:y2, x1:x2] = True
                mask = mask & roi_mask

            cloud_masked = cloud[mask]
            color_masked = color_rgb[mask]

            if len(cloud_masked) < 100:
                self.get_logger().warn(
                    f"Too few valid workspace points ({len(cloud_masked)}), skipping",
                    throttle_duration_sec=2.0,
                )
                return

            if len(cloud_masked) >= self._num_point:
                idxs = np.random.choice(len(cloud_masked), self._num_point, replace=False)
            else:
                idxs1 = np.arange(len(cloud_masked))
                idxs2 = np.random.choice(len(cloud_masked),
                                         self._num_point - len(cloud_masked),
                                         replace=True)
                idxs = np.concatenate([idxs1, idxs2])

            cloud_sampled = cloud_masked[idxs]

            end_points = {
                "point_clouds": torch.from_numpy(
                    cloud_sampled[np.newaxis].astype(np.float32)
                ).to(self._device),
                "cloud_colors": color_masked[idxs],
            }
        except Exception as exc:
            self.get_logger().error(f"Point cloud preprocessing failed: {exc}")
            return

        try:
            with torch.no_grad():
                end_points = self._net(end_points)
                grasp_preds = pred_decode(end_points)
            gg = GraspGroup(grasp_preds[0].detach().cpu().numpy())
        except Exception as exc:
            self.get_logger().error(f"GraspNet inference failed: {exc}")
            return

        if self._collision_thresh > 0 and len(gg) > 0:
            try:
                mfcdetector = ModelFreeCollisionDetector(
                    cloud_masked, voxel_size=self._voxel_size
                )
                collision_mask = mfcdetector.detect(
                    gg, approach_dist=0.05, collision_thresh=self._collision_thresh
                )
                gg = gg[~collision_mask]
            except Exception as exc:
                self.get_logger().warn(f"Collision detection failed: {exc}")

        if len(gg) == 0:
            return

        gg = gg.nms()
        gg.sort_by_score()
        gg = gg[: min(self._topk, len(gg))]

        camera_frame = self._camera_frame_param

        arr = GraspCandidateArray()
        arr.header.stamp = depth_msg.header.stamp
        arr.header.frame_id = self._base_frame

        for g in gg:
            R = g.rotation_matrix
            T = g.translation

            result = self._transform_pose_to_base(
                float(T[0]), float(T[1]), float(T[2]), R, camera_frame
            )
            if result is None:
                continue
            px, py, pz, qx, qy, qz, qw, _R_base = result

            gc = GraspCandidate()
            gc.header.stamp = depth_msg.header.stamp
            gc.header.frame_id = self._base_frame
            gc.pose.position.x = px
            gc.pose.position.y = py
            gc.pose.position.z = pz
            gc.pose.orientation.x = qx
            gc.pose.orientation.y = qy
            gc.pose.orientation.z = qz
            gc.pose.orientation.w = qw
            gc.score = float(g.score)
            gc.width = float(g.width)
            gc.height = float(g.height)
            gc.depth = float(g.depth)
            gc.object_id = int(g.object_id)
            arr.grasps.append(gc)

        self._grasp_pub.publish(arr)

        if not hasattr(self, "_first_publish_logged"):
            self.get_logger().info(
                f"Publishing /graspnet/grasps "
                f"(frame_id={arr.header.frame_id}, grasps={len(arr.grasps)})"
            )
            self._first_publish_logged = True

        if self._publish_debug_image:
            self._publish_debug(color_bgr, arr)

        if self._enable_o3d_vis:
            self._update_o3d(cloud_masked, color_masked, gg, depth_msg)

    def _update_o3d(self, cloud_masked, color_masked, gg, depth_msg):
        with self._o3d_lock:
            self._o3d_points_cam = cloud_masked.astype(np.float32)
            self._o3d_colors_cam = color_masked.astype(np.float32)
            self._o3d_grasps_cam = gg
            self._o3d_new_data.set()

    def _on_detect(self, request, response):
        if self._net is None:
            self.get_logger().error("GraspNet model not loaded, cannot detect")
            response.grasp_candidates = GraspCandidateArray()
            return response
        if self._latest_color is None or self._latest_depth is None:
            self.get_logger().error("No camera frame received yet")
            response.grasp_candidates = GraspCandidateArray()
            return response
        if not self._camera_intrinsics_initialized:
            self.get_logger().error("Camera intrinsics not received yet")
            response.grasp_candidates = GraspCandidateArray()
            return response

        color_bgr = self._bridge.imgmsg_to_cv2(
            self._latest_color, desired_encoding="bgr8"
        )
        color_rgb = color_bgr[:, :, ::-1].astype(np.float32) / 255.0
        depth = self._bridge.imgmsg_to_cv2(
            self._latest_depth, desired_encoding="mono16"
        )
        depth_scale = 1000.0

        h, w = depth.shape
        camera = GNCameraInfo(w, h, float(self._fx), float(self._fy),
                              float(self._cx), float(self._cy), depth_scale)

        try:
            cloud = create_point_cloud_from_depth_image(depth, camera, organized=True)
            mask = depth > 0
            cloud_masked = cloud[mask]
            if len(cloud_masked) < 100:
                self.get_logger().error("Too few points for detect service")
                response.grasp_candidates = GraspCandidateArray()
                return response

            if len(cloud_masked) >= self._num_point:
                idxs = np.random.choice(len(cloud_masked), self._num_point, replace=False)
            else:
                idxs1 = np.arange(len(cloud_masked))
                idxs2 = np.random.choice(len(cloud_masked),
                                         self._num_point - len(cloud_masked),
                                         replace=True)
                idxs = np.concatenate([idxs1, idxs2])

            cloud_sampled = cloud_masked[idxs]
            end_points = {
                "point_clouds": torch.from_numpy(
                    cloud_sampled[np.newaxis].astype(np.float32)
                ).to(self._device),
                "cloud_colors": color_rgb[idxs],
            }
        except Exception as exc:
            self.get_logger().error(f"Detect service preprocessing failed: {exc}")
            response.grasp_candidates = GraspCandidateArray()
            return response

        try:
            with torch.no_grad():
                end_points = self._net(end_points)
                grasp_preds = pred_decode(end_points)
            gg = GraspGroup(grasp_preds[0].detach().cpu().numpy())
        except Exception as exc:
            self.get_logger().error(f"Detect service inference failed: {exc}")
            response.grasp_candidates = GraspCandidateArray()
            return response

        if self._collision_thresh > 0 and len(gg) > 0:
            mfcdetector = ModelFreeCollisionDetector(
                cloud_masked, voxel_size=self._voxel_size
            )
            collision_mask = mfcdetector.detect(
                gg, approach_dist=0.05, collision_thresh=self._collision_thresh
            )
            gg = gg[~collision_mask]

        gg = gg.nms()
        gg.sort_by_score()
        gg = gg[: min(self._topk, len(gg))]

        camera_frame = self._camera_frame_param

        arr = GraspCandidateArray()
        arr.header.frame_id = self._base_frame

        for g in gg:
            R = g.rotation_matrix
            T = g.translation
            result = self._transform_pose_to_base(
                float(T[0]), float(T[1]), float(T[2]), R, camera_frame
            )
            if result is None:
                continue
            px, py, pz, qx, qy, qz, qw, _R_base = result
            gc = GraspCandidate()
            gc.header.frame_id = self._base_frame
            gc.pose.position.x = px
            gc.pose.position.y = py
            gc.pose.position.z = pz
            gc.pose.orientation.x = qx
            gc.pose.orientation.y = qy
            gc.pose.orientation.z = qz
            gc.pose.orientation.w = qw
            gc.score = float(g.score)
            gc.width = float(g.width)
            gc.height = float(g.height)
            gc.depth = float(g.depth)
            gc.object_id = int(g.object_id)
            arr.grasps.append(gc)

        response.grasp_candidates = arr
        return response

    # ── Helpers ────────────────────────────────────────────────────────

    def _transform_pose_to_base(
        self, x_cam: float, y_cam: float, z_cam: float,
        R_cam: np.ndarray, camera_frame: str,
    ):
        """将相机坐标系下的位姿 (R, t) 变换到 base_frame。

        t_base = R_cam2base * t_cam + t_cam2base
        R_base = R_cam2base * R_cam
        """
        pose_cam = PoseStamped()
        pose_cam.header.stamp = Time(seconds=0, nanoseconds=0).to_msg()
        pose_cam.header.frame_id = camera_frame
        pose_cam.pose.position.x = float(x_cam)
        pose_cam.pose.position.y = float(y_cam)
        pose_cam.pose.position.z = float(z_cam)
        quat = quaternion_from_rotation_matrix(R_cam)
        pose_cam.pose.orientation.x = quat[0]
        pose_cam.pose.orientation.y = quat[1]
        pose_cam.pose.orientation.z = quat[2]
        pose_cam.pose.orientation.w = quat[3]

        try:
            # 用 tf2 获取变换并应用到完整位姿
            transform = self._tf_buffer.lookup_transform(
                self._base_frame, camera_frame,
                Time(seconds=0, nanoseconds=0).to_msg(),
                timeout=Duration(seconds=0.1),
            )
            pose_base = tf2_geometry_msgs.do_transform_pose(
                pose_cam.pose, transform.transform
            )
        except Exception as exc:
            self.get_logger().warn(
                f"TF transform failed: {camera_frame} -> {self._base_frame}: {exc}",
                throttle_duration_sec=2.0,
            )
            return None

        pos = pose_base.position
        ori = pose_base.orientation
        R_base = rotation_matrix_from_quaternion(ori.x, ori.y, ori.z, ori.w)
        return (float(pos.x), float(pos.y), float(pos.z),
                float(ori.x), float(ori.y), float(ori.z), float(ori.w),
                R_base)

    def _publish_debug(self, color_bgr, arr: GraspCandidateArray):
        if self._debug_pub is None:
            return
        try:
            import cv2
            img = color_bgr.copy()
            fx, fy, cx, cy = (
                float(self._fx), float(self._fy),
                float(self._cx), float(self._cy),
            )
            for i, gc in enumerate(arr.grasps):
                color = (0, 0, 255) if i == 0 else (0, 255, 0)
                cv2.putText(img, f"#{i} s={gc.score:.2f} w={gc.width:.3f}",
                            (10, 30 + i * 20),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 2)
            debug_msg = self._bridge.cv2_to_imgmsg(img, encoding="bgr8")
            debug_msg.header = arr.header
            self._debug_pub.publish(debug_msg)
        except Exception as exc:
            self.get_logger().warn(f"Debug image publish failed: {exc}")

    # ── Open3D visualization (threaded) ────────────────────────────

    def _start_o3d_vis(self):
        import open3d as o3d
        self._o3d_vis = o3d.visualization.Visualizer()
        self._o3d_vis.create_window(window_name="GraspNet 3D (camera frame)", width=960, height=720)
        ctr = self._o3d_vis.get_view_control()
        ctr.set_front([0, 0, -1])
        ctr.set_up([0, -1, 0])
        self._o3d_thread = threading.Thread(target=self._o3d_vis_loop, daemon=True)
        self._o3d_thread.start()
        self.get_logger().info("Open3D visualization window started")

    def _o3d_vis_loop(self):
        import open3d as o3d
        is_first = True
        cloud_geom = None
        gripper_geoms = []
        while rclpy.ok():
            if not self._o3d_new_data.wait(timeout=0.1):
                self._o3d_vis.poll_events()
                self._o3d_vis.update_renderer()
                continue
            self._o3d_new_data.clear()

            with self._o3d_lock:
                points = self._o3d_points_cam
                colors = self._o3d_colors_cam
                grasps = self._o3d_grasps_cam

            if points is None or len(points) == 0:
                continue

            if cloud_geom is None:
                cloud_geom = o3d.geometry.PointCloud()
                self._o3d_vis.add_geometry(cloud_geom)
            cloud_geom.points = o3d.utility.Vector3dVector(points)
            cloud_geom.colors = o3d.utility.Vector3dVector(colors)

            for geom in gripper_geoms:
                self._o3d_vis.remove_geometry(geom, reset_bounding_box=False)
            gripper_geoms.clear()

            if grasps is not None and len(grasps) > 0:
                topk = min(self._o3d_topk, len(grasps))
                for i in range(topk):
                    color = (1.0, 0.0, 0.0) if i == 0 else (0.0, 0.8, 0.0)
                    geom = grasps[i].to_open3d_geometry(color=color)
                    self._o3d_vis.add_geometry(geom, reset_bounding_box=False)
                    gripper_geoms.append(geom)

            if is_first:
                self._o3d_vis.reset_view_point(True)
                is_first = False

            self._o3d_vis.poll_events()
            self._o3d_vis.update_renderer()

    def destroy_node(self):
        if self._o3d_vis is not None:
            try:
                self._o3d_vis.destroy_window()
            except Exception:
                pass
        super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = GraspNetNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as exc:
        node.get_logger().error(f"Node error: {exc}")
    finally:
        try:
            node.destroy_node()
        except Exception:
            pass
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == "__main__":
    main()
