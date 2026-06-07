import os
import sys

_PKG_DIR = os.path.dirname(os.path.abspath(__file__))
for _sub in ["models", "utils", "dataset", ""]:
    _p = os.path.join(_PKG_DIR, _sub)
    if os.path.isdir(_p) and _p not in sys.path:
        sys.path.insert(0, _p)

import threading
import time as _time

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
from geometry_msgs.msg import PoseStamped, Pose, Quaternion, Point
from std_msgs.msg import Header, ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray
from magpie_interfaces.msg import GraspCandidate, GraspCandidateArray, ObjectPoseArray
from magpie_interfaces.srv import DetectGrasps

import tf2_ros
import tf2_geometry_msgs

from cv_bridge import CvBridge
from graspnet import GraspNet, pred_decode
from collision_detector import ModelFreeCollisionDetector
from data_utils import CameraInfo as GNCameraInfo, create_point_cloud_from_depth_image
from graspnetAPI import GraspGroup


def quaternion_from_rotation_matrix(R):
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

    def __init__(self) -> None:
        super().__init__("graspnet_node")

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
        self.declare_parameter("publish_debug_image", True)
        self.declare_parameter("publish_markers", True)
        self.declare_parameter("marker_lifetime_sec", 1.0)
        self.declare_parameter("depth_min", 0.1)
        self.declare_parameter("depth_max", 3.0)
        self.declare_parameter("inference_every_n_frames", 1)
        self.declare_parameter("enable_o3d_vis", False)
        self.declare_parameter("o3d_topk", 10)
        self.declare_parameter("use_dynamic_roi", True)
        self.declare_parameter("dynamic_roi_margin_px", 80)
        self.declare_parameter("dynamic_roi_z_min", 0.1)
        self.declare_parameter("dynamic_roi_z_max", 1.5)
        self.declare_parameter("predicted_pose_topic", "/object_pose/predicted")
        self.declare_parameter("predicted_pose_topic_fallback", "/object_pose/target")
        self.declare_parameter("stats_log_interval_sec", 5.0)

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
        self._publish_markers = (
            self.get_parameter("publish_markers").get_parameter_value().bool_value
        )
        self._marker_lifetime_sec = (
            self.get_parameter("marker_lifetime_sec").get_parameter_value().double_value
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
        self._use_dynamic_roi = (
            self.get_parameter("use_dynamic_roi").get_parameter_value().bool_value
        )
        self._dynamic_roi_margin_px = (
            self.get_parameter("dynamic_roi_margin_px").get_parameter_value().integer_value
        )
        self._dynamic_roi_z_min = (
            self.get_parameter("dynamic_roi_z_min").get_parameter_value().double_value
        )
        self._dynamic_roi_z_max = (
            self.get_parameter("dynamic_roi_z_max").get_parameter_value().double_value
        )
        self._predicted_pose_topic = (
            self.get_parameter("predicted_pose_topic").get_parameter_value().string_value
        )
        self._predicted_pose_topic_fallback = (
            self.get_parameter("predicted_pose_topic_fallback").get_parameter_value().string_value
        )
        self._stats_log_interval_sec = (
            self.get_parameter("stats_log_interval_sec").get_parameter_value().double_value
        )

        self._net = None
        self._device = torch.device("cuda:0" if torch.cuda.is_available() else "cpu")
        self._load_model()

        self._camera_frame_from_depth = None
        self._fx = None
        self._fy = None
        self._cx = None
        self._cy = None
        self._camera_intrinsics_initialized = False

        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)

        self._bridge = CvBridge()

        self._latest_color = None
        self._latest_depth = None
        self._frame_count = 0

        self._predicted_poses: dict[str, tuple] = {}
        self._predicted_poses_lock = threading.Lock()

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
        pose_qos = QoSProfile(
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

        self._pred_pose_sub = self.create_subscription(
            ObjectPoseArray,
            self._predicted_pose_topic,
            self._on_predicted_poses,
            pose_qos,
        )
        self.get_logger().info(
            f"Subscribed to predicted poses: {self._predicted_pose_topic}"
        )

        if self._predicted_pose_topic_fallback:
            self._pred_pose_fallback_sub = self.create_subscription(
                ObjectPoseArray,
                self._predicted_pose_topic_fallback,
                self._on_predicted_poses,
                pose_qos,
            )
            self.get_logger().info(
                f"Subscribed to fallback poses: {self._predicted_pose_topic_fallback}"
            )

        self._grasp_pub = self.create_publisher(
            GraspCandidateArray, "/graspnet/grasps", 5
        )
        self._grasp_pub_per_object = {}

        if self._publish_debug_image:
            self._debug_pub = self.create_publisher(Image, "/graspnet/debug_image", 10)
        else:
            self._debug_pub = None

        if self._publish_markers:
            self._marker_pub = self.create_publisher(
                MarkerArray, "/graspnet/markers", 10
            )
        else:
            self._marker_pub = None

        self._srv_cb_group = ReentrantCallbackGroup()
        self._detect_srv = self.create_service(
            DetectGrasps,
            "/graspnet/detect",
            self._on_detect,
            callback_group=self._srv_cb_group,
        )

        self._o3d_vis = None
        self._o3d_thread = None
        self._o3d_lock = threading.Lock()
        self._o3d_new_data = threading.Event()
        self._o3d_points_cam = None
        self._o3d_colors_cam = None
        self._o3d_grasps_cam = None
        if self._enable_o3d_vis:
            self._start_o3d_vis()

        self._stats_inference_count = 0
        self._stats_total_inference_time = 0.0
        self._stats_last_log_time = _time.monotonic()

        self.get_logger().info(
            f"graspnet_node started. device={self._device}, "
            f"checkpoint={os.path.basename(self._checkpoint_path) if self._checkpoint_path else 'NONE'}"
            f", o3d_vis={self._enable_o3d_vis}"
            f", publish_markers={self._publish_markers}"
            f", dynamic_roi={self._use_dynamic_roi}"
        )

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
                f"cx={self._cx:.1f} cy={self._cy:.1f} "
                f"depth_frame={self._camera_frame_from_depth} "
                f"(TF via camera_frame='{self._camera_frame_param}')"
            )

    def get_camera_frame(self) -> str:
        return self._camera_frame_param

    def _on_predicted_poses(self, msg: ObjectPoseArray) -> None:
        frame_id = msg.header.frame_id
        stamp = msg.header.stamp
        for obj_pose in msg.objects:
            name = obj_pose.item
            pose = obj_pose.pose
            with self._predicted_poses_lock:
                self._predicted_poses[name] = (pose, frame_id, stamp)

    def _get_dynamic_roi_from_poses(self, w: int, h: int):
        with self._predicted_poses_lock:
            if not self._predicted_poses:
                return None
            poses_snapshot = dict(self._predicted_poses)

        margin = self._dynamic_roi_margin_px
        fx = self._fx or 1.0
        fy = self._fy or 1.0
        cx = self._cx or float(w) / 2.0
        cy = self._cy or float(h) / 2.0

        x_min, y_min = w, h
        x_max, y_max = 0, 0

        for name, (pose, src_frame, stamp) in poses_snapshot.items():
            obj_x = float(pose.position.x)
            obj_y = float(pose.position.y)
            obj_z = float(pose.position.z)

            if obj_z <= self._dynamic_roi_z_min or obj_z >= self._dynamic_roi_z_max:
                continue

            if src_frame != self.get_camera_frame():
                if not self._try_project_point_to_camera(
                    obj_x, obj_y, obj_z, src_frame
                ):
                    continue
                px_cam, py_cam, pz_cam = (
                    self._last_projected
                )
                if pz_cam <= 0:
                    continue
                u = int(px_cam * fx / pz_cam + cx)
                v = int(py_cam * fy / pz_cam + cy)
            else:
                if obj_z <= 0:
                    continue
                u = int(obj_x * fx / obj_z + cx)
                v = int(obj_y * fy / obj_z + cy)

            u = max(0, min(w - 1, u))
            v = max(0, min(h - 1, v))

            x_min = min(x_min, u)
            y_min = min(y_min, v)
            x_max = max(x_max, u)
            y_max = max(y_max, v)

        if x_min >= x_max or y_min >= y_max:
            return None

        x_min = max(0, x_min - margin)
        y_min = max(0, y_min - margin)
        x_max = min(w, x_max + margin)
        y_max = min(h, y_max + margin)

        return (x_min, y_min, x_max, y_max)

    _last_projected = (0.0, 0.0, 0.0)

    def _try_project_point_to_camera(self, x, y, z, src_frame) -> bool:
        try:
            p = PoseStamped()
            p.header.frame_id = src_frame
            p.header.stamp = Time(seconds=0, nanoseconds=0).to_msg()
            p.pose.position.x = float(x)
            p.pose.position.y = float(y)
            p.pose.position.z = float(z)
            p.pose.orientation.w = 1.0

            camera_frame = self.get_camera_frame()
            transform = self._tf_buffer.lookup_transform(
                camera_frame, src_frame,
                Time(seconds=0, nanoseconds=0).to_msg(),
                timeout=Duration(seconds=0.05),
            )
            pose_cam = tf2_geometry_msgs.do_transform_pose(p.pose, transform)
            self._last_projected = (
                float(pose_cam.position.x),
                float(pose_cam.position.y),
                float(pose_cam.position.z),
            )
            return True
        except Exception:
            return False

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

        t_start = _time.perf_counter()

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
                    gray = self._bridge.imgmsg_to_cv2(color_msg, desired_encoding="passthrough")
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
                depth_cv = self._bridge.imgmsg_to_cv2(depth_msg, desired_encoding="passthrough")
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

            roi_info = None
            if self._use_dynamic_roi:
                dynamic_roi = self._get_dynamic_roi_from_poses(w, h)
                if dynamic_roi is not None:
                    roi_info = dynamic_roi
                    dr_x1, dr_y1, dr_x2, dr_y2 = dynamic_roi
                    roi_mask = np.zeros_like(mask, dtype=bool)
                    roi_mask[dr_y1:dr_y2, dr_x1:dr_x2] = True
                    mask = mask & roi_mask
                elif self._roi_x2 > self._roi_x1 and self._roi_y2 > self._roi_y1:
                    roi_info = (self._roi_x1, self._roi_y1, self._roi_x2, self._roi_y2)
                    roi_mask = np.zeros_like(mask, dtype=bool)
                    x1 = max(0, min(self._roi_x1, w - 1))
                    x2 = max(0, min(self._roi_x2, w))
                    y1 = max(0, min(self._roi_y1, h - 1))
                    y2 = max(0, min(self._roi_y2, h))
                    roi_mask[y1:y2, x1:x2] = True
                    mask = mask & roi_mask
            elif self._roi_x2 > self._roi_x1 and self._roi_y2 > self._roi_y1:
                roi_info = (self._roi_x1, self._roi_y1, self._roi_x2, self._roi_y2)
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
            t_infer = _time.perf_counter()
            with torch.no_grad():
                end_points = self._net(end_points)
                grasp_preds = pred_decode(end_points)
            gg = GraspGroup(grasp_preds[0].detach().cpu().numpy())
            t_infer_end = _time.perf_counter()
            self._stats_total_inference_time += (t_infer_end - t_infer)
            self._stats_inference_count += 1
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

        gg = gg.nms()
        gg.sort_by_score()
        gg = gg[: min(self._topk, len(gg))]

        camera_frame = self.get_camera_frame()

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

        if self._publish_markers and self._marker_pub is not None:
            self._publish_grasp_markers(arr)

        if self._publish_debug_image and color_bgr is not None:
            self._publish_debug(color_bgr, arr, roi_info)

        if self._enable_o3d_vis:
            self._update_o3d(cloud_masked, color_masked, gg, depth_msg)

        t_now = _time.monotonic()
        if t_now - self._stats_last_log_time >= self._stats_log_interval_sec:
            self._log_stats(t_now)

    def _log_stats(self, t_now: float):
        if self._stats_inference_count == 0:
            self._stats_last_log_time = t_now
            return
        avg_time = self._stats_total_inference_time / self._stats_inference_count
        fps = 1.0 / avg_time if avg_time > 0 else 0.0
        self.get_logger().info(
            f"[Stats] inference_count={self._stats_inference_count}, "
            f"avg_infer_time={avg_time*1000:.1f}ms, fps={fps:.1f}, "
            f"gpu={torch.cuda.memory_allocated()/1024**2:.0f}MB" if torch.cuda.is_available() else ""
        )
        self._stats_inference_count = 0
        self._stats_total_inference_time = 0.0
        self._stats_last_log_time = t_now

    def _publish_grasp_markers(self, arr: GraspCandidateArray):
        marker_array = MarkerArray()
        now = self.get_clock().now().to_msg()

        for i, gc in enumerate(arr.grasps):
            marker = Marker()
            marker.header.frame_id = arr.header.frame_id
            marker.header.stamp = now
            marker.ns = "graspnet_grasps"
            marker.id = i
            marker.type = Marker.ARROW
            marker.action = Marker.ADD
            marker.pose = gc.pose
            marker.scale.x = 0.08
            marker.scale.y = 0.015
            marker.scale.z = 0.015
            marker.lifetime = Duration(seconds=self._marker_lifetime_sec).to_msg()

            if i == 0:
                marker.color.r = 1.0
                marker.color.g = 0.0
                marker.color.b = 0.0
                marker.color.a = 1.0
            else:
                marker.color.r = 0.0
                marker.color.g = 1.0
                marker.color.b = 0.0
                marker.color.a = 0.6

            marker_array.markers.append(marker)

            text_marker = Marker()
            text_marker.header.frame_id = arr.header.frame_id
            text_marker.header.stamp = now
            text_marker.ns = "graspnet_labels"
            text_marker.id = i
            text_marker.type = Marker.TEXT_VIEW_FACING
            text_marker.action = Marker.ADD
            text_marker.pose.position.x = float(gc.pose.position.x)
            text_marker.pose.position.y = float(gc.pose.position.y)
            text_marker.pose.position.z = float(gc.pose.position.z) + 0.03
            text_marker.pose.orientation.w = 1.0
            text_marker.scale.z = 0.025
            text_marker.lifetime = Duration(seconds=self._marker_lifetime_sec).to_msg()
            text_marker.text = f"#{i} s={gc.score:.2f}"
            text_marker.color.r = 1.0
            text_marker.color.g = 1.0
            text_marker.color.b = 1.0
            text_marker.color.a = 1.0
            marker_array.markers.append(text_marker)

        self._marker_pub.publish(marker_array)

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

        camera_frame = self.get_camera_frame()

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

    def _transform_pose_to_base(
        self, x_cam: float, y_cam: float, z_cam: float,
        R_cam: np.ndarray, camera_frame: str,
    ):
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
            transform = self._tf_buffer.lookup_transform(
                self._base_frame, camera_frame,
                Time(seconds=0, nanoseconds=0).to_msg(),
                timeout=Duration(seconds=0.1),
            )
            pose_base = tf2_geometry_msgs.do_transform_pose(
                pose_cam.pose, transform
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

    def _publish_debug(self, color_bgr, arr: GraspCandidateArray, roi_info=None):
        if self._debug_pub is None:
            return
        try:
            import cv2
            img = color_bgr.copy()
            h, w = img.shape[:2]
            fx, fy, cx, cy = (
                float(self._fx), float(self._fy),
                float(self._cx), float(self._cy),
            )

            if roi_info is not None:
                rx1, ry1, rx2, ry2 = roi_info
                cv2.rectangle(img, (int(rx1), int(ry1)), (int(rx2), int(ry2)),
                              (255, 255, 0), 2)
                label = "dynamic_roi" if self._use_dynamic_roi else "static_roi"
                cv2.putText(img, f"ROI({label})", (int(rx1), int(ry1) - 5),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 0), 1)

            if self._predicted_poses:
                with self._predicted_poses_lock:
                    pose_snap = dict(self._predicted_poses)
                for name, (pose, src_frame, stamp) in pose_snap.items():
                    obj_x = float(pose.position.x)
                    obj_y = float(pose.position.y)
                    obj_z = float(pose.position.z)
                    if obj_z <= 0:
                        continue
                    if src_frame == self.get_camera_frame():
                        u = int(obj_x * fx / obj_z + cx)
                        v = int(obj_y * fy / obj_z + cy)
                    else:
                        self._try_project_point_to_camera(
                            obj_x, obj_y, obj_z, src_frame
                        )
                        px_c, py_c, pz_c = self._last_projected
                        if pz_c <= 0:
                            continue
                        u = int(px_c * fx / pz_c + cx)
                        v = int(py_c * fy / pz_c + cy)
                    u = max(0, min(w - 1, u))
                    v = max(0, min(h - 1, v))
                    cv2.circle(img, (u, v), 8, (0, 255, 255), 2)
                    cv2.putText(img, name, (u + 10, v),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 255, 255), 1)

            for i, gc in enumerate(arr.grasps):
                color = (0, 0, 255) if i == 0 else (0, 255, 0)
                cv2.putText(img, f"#{i} s={gc.score:.2f} w={gc.width:.3f}",
                            (10, 30 + i * 20),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 2)

            avg_fps = (1.0 / (self._stats_total_inference_time / max(1, self._stats_inference_count))
                       if self._stats_inference_count > 0 else 0.0)
            cv2.putText(img, f"FPS: {avg_fps:.1f} | grasps: {len(arr.grasps)}",
                        (10, h - 10),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)

            debug_msg = self._bridge.cv2_to_imgmsg(img, encoding="bgr8")
            debug_msg.header = arr.header
            self._debug_pub.publish(debug_msg)
        except Exception as exc:
            self.get_logger().warn(f"Debug image publish failed: {exc}")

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
