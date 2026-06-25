import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    HistoryPolicy,
)
from rclpy.time import Time
import time as _time

from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PointStamped
from magpie_interfaces.msg import TrackingResult, ObjectPose, ObjectPoseArray
from magpie_interfaces.srv import StopTracking

import tf2_ros
import tf2_geometry_msgs   # 关键：必须导入，哪怕看起来“没用”
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster
from geometry_msgs.msg import TransformStamped

from cv_bridge import CvBridge
import numpy as np
from object_pose_pkg.object_pose_algorithm import (
    get_robust_3d_centroid,
    prune_timeout,
    update_object_cache,
)



class ObjectPoseNode(Node):
    """将 2D 跟踪结果转换为机器人基座下的 3D 位姿，并发布。

    整体逻辑（数据流）：
    1) 输入：/tracking/result（2D bbox + 物体名）、/camera/depth/image_raw、/camera/depth/camera_info
    2) 2D→3D（相机系）：用 bbox 中心 (u,v) + bbox 内深度 → 相机坐标系 (X_cam, Y_cam, Z_cam)
    3) 相机系→基座系：用 TF 把 (X_cam,Y_cam,Z_cam) 变换到 base_frame（如 base_link）
    4) 平滑：对 base 下位置做一阶低通滤波，减小抖动
    5) 输出：ObjectPoseArray 发布到 /object_pose/target；每个物体一条 TF（parent=base_frame, child=物体名，位姿已在 base 下）

    多对象支持（v2）：不再使用 message_filters.ApproximateTimeSynchronizer 做1对1同步。
    改为：缓存 /tracking/result 的全量对象，当新深度帧到达时，对所有已缓存对象统一计算3D位姿。
    这解决了原设计在 ≥3 个对象时 ApproximateTimeSynchronizer 匹配不全导致部分对象位姿丢失的bug。
    """

    def __init__(self) -> None:
        super().__init__("object_pose_node")

        # Parameters
        self.declare_parameter("depth_min", 0.1)
        self.declare_parameter("depth_max", 5.0)
        # 位姿平滑参数（0-1，越小越平滑）
        self.declare_parameter("position_smoothing_alpha", 0.3)
        # 输出位姿的参考系（眼在手外）
        self.declare_parameter("base_frame", "base_link")
        # 相机 frame_id（静态 TF 的 child；若深度图带 frame_id 则变换时优先用深度图的）
        self.declare_parameter("camera_frame", "camera_link")
        # 超过此时间（秒）未收到更新的物体从缓存中移除，避免发布已不再跟踪的物体
        self.declare_parameter("pose_cache_timeout", 0.5)
        # bbox 中心 ROI 缩放比例（0.05-1.0），越小越聚焦中心
        self.declare_parameter("depth_roi_shrink", 0.4)
        # 深度百分位数（0-100），越小越靠前（取物体前表面），越大越靠后（更抗噪）
        self.declare_parameter("depth_percentile", 10.0)
        # 物体 TF 定时发布频率（Hz），持续发布以保证 TF 树中始终有最新变换（避免动态 TF 被 buffer  prune）
        self.declare_parameter("object_tf_publish_rate", 10.0)
        # --- 新增：临近距离冻结阈值（米） ---
        self.declare_parameter("proximity_freeze_distance", 0.15)
        # 深度调试开关，默认关闭以减少日志量
        self.declare_parameter("debug_depth", False)
        self.declare_parameter("debug_freeze", False)
        # 跟踪缓存超时（秒）：过期的 tracking 结果从缓存移除，防止积攒不再跟踪的旧对象
        self.declare_parameter("tracking_cache_timeout", 2.0)
        
        self.proximity_freeze_distance = (self.get_parameter("proximity_freeze_distance").get_parameter_value().double_value)
        self.debug_depth = (self.get_parameter("debug_depth").get_parameter_value().bool_value)
        self.debug_freeze = (self.get_parameter("debug_freeze").get_parameter_value().bool_value)
        self.depth_min = self.get_parameter("depth_min").get_parameter_value().double_value
        self.depth_max = self.get_parameter("depth_max").get_parameter_value().double_value

        self.position_smoothing_alpha = (
            self.get_parameter("position_smoothing_alpha")
            .get_parameter_value()
            .double_value
        )
        self.base_frame = self.get_parameter("base_frame").get_parameter_value().string_value
        self.camera_frame = self.get_parameter("camera_frame").get_parameter_value().string_value
        self.pose_cache_timeout = (
            self.get_parameter("pose_cache_timeout").get_parameter_value().double_value
        )
        self.depth_roi_shrink = (
            self.get_parameter("depth_roi_shrink").get_parameter_value().double_value
        )
        self.depth_percentile = (
            self.get_parameter("depth_percentile").get_parameter_value().double_value
        )
        self._object_tf_publish_rate = (
            self.get_parameter("object_tf_publish_rate").get_parameter_value().double_value
        )
        self._tracking_cache_timeout = (
            self.get_parameter("tracking_cache_timeout").get_parameter_value().double_value
        )
        # 启动预热时间（秒）：在此时间窗口内，未收到深度首帧时不打印告警，避免启动抖动造成误报
        self.declare_parameter("startup_warmup_sec", 2.0)
        self._startup_warmup_sec = (
            self.get_parameter("startup_warmup_sec").get_parameter_value().double_value
        )
        # 手眼标定 JSON 文件路径（空=使用旧的硬编码 mic_link → camera_link）
        self.declare_parameter("calibration_json", "")
        self._calibration_json = (
            self.get_parameter("calibration_json").get_parameter_value().string_value
        )
        # 初始化内参
        self._init_intrinsics()
        # TF
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.static_tf_broadcaster = StaticTransformBroadcaster(self)

        self._publish_camera_extrinsic_tf()

        # Bridge
        self.bridge = CvBridge()

        # 每个物体在 base_frame 下的上一帧位置，用于时间平滑
        self._last_positions: dict[str, np.ndarray] = {}
        # 多物体：每个 object_name 对应的最新 ObjectPose，用于汇总发布 ObjectPoseArray
        self._object_poses: dict[str, ObjectPose] = {}
        # 每个物体最后一次更新的时间（rclpy 时间），用于超时剔除不再被跟踪的物体
        self._object_last_stamp: dict[str, int] = {}

        # v2: 跟踪结果缓存 —— 存储每个对象最新的 TrackingResult
        self._tracking_cache: dict[str, TrackingResult] = {}
        self._tracking_cache_time: dict[str, float] = {}

        # Subscribers — 使用常规订阅代替 message_filters，支持多对象批量处理
        depth_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )
        self.tracking_sub = self.create_subscription(
            TrackingResult, "/tracking/result", self._on_tracking, 10)
        self.depth_sub = self.create_subscription(
            Image, "/camera/depth/image_raw", self._on_depth, qos_profile=depth_qos)

        # 使用深度图对应的内参
        self.camera_info_sub = self.create_subscription(
            CameraInfo,
            "/camera/depth/camera_info",
            self._on_camera_info,
            depth_qos,
        )

        # Publisher
        self.pose_pub = self.create_publisher(
            ObjectPoseArray,
            "/object_pose/target",
            5,
        )
        self.object_debug_pub = self.create_publisher(
            Image,
            "/object_debug",
            10,
        )

        # 定时器：持续发布已缓存物体的 TF，避免动态 TF 因“只发一次”被 buffer 丢弃，导致 tf2_echo/view_frames 看不到
        if self._object_tf_publish_rate > 0:
            period_sec = 1.0 / self._object_tf_publish_rate
            self._tf_timer = self.create_timer(period_sec, self._timer_publish_object_tfs)
        else:
            self._tf_timer = None
            
        # 停止标志：防止 stop 后新到消息重新填充缓存（恶性bug修复）
        self._stopped = False
        self._stop_time = 0.0
        self._stop_resume_timeout = 3.0  # 3秒后若仍有新session数据到来则自动恢复

        # 增加清空历史记录的 StopTracking 服务
        self._stop_srv = self.create_service(StopTracking, "/object_pose/stop", self._stop_callback)

        # Publish throttle: only publish ObjectPoseArray at most once every
        # _pub_interval_ms.  Prevents N redundant publishes per frame when
        # tracking N objects (each sync callback was publishing the full array).
        self._pub_interval_ns = 15_000_000  # 15 ms → max ~66 Hz
        self._last_pub_ns = 0

        self.get_logger().info("object_pose_node started (v2 batch-mode).")

    def _stop_callback(self, request, response):
        """服务回调：清空所有目标的三维位姿平滑缓存记录，并设置停止标志"""
        count = len(self._last_positions)
        self._last_positions.clear()
        self._object_poses.clear()
        self._object_last_stamp.clear()
        self._tracking_cache.clear()
        self._tracking_cache_time.clear()
        
        self._stopped = True
        self._stop_time = _time.monotonic()
        
        response.success = True
        response.message = f"Cleared {count} object pose histories."
        self.get_logger().info(f"Object pose stop requested. {response.message}")
        return response

    def _init_intrinsics(self) -> None:
        self._camera_frame_from_depth = None
        self._fx = None
        self._fy = None
        self._cx = None
        self._cy = None
        self._camera_intrinsics_initialized = False

    # --- Callbacks ---

    def _on_camera_info(self, msg: CameraInfo) -> None:
        if not self._camera_intrinsics_initialized:
            self._camera_frame_from_depth = msg.header.frame_id
            self._fx = float(msg.k[0])
            self._fy = float(msg.k[4])
            self._cx = float(msg.k[2])
            self._cy = float(msg.k[5])
            self._camera_intrinsics_initialized = True
            self.get_logger().info(
                f"Camera intrinsics initialized: fx={self._fx}, fy={self._fy}, cx={self._cx}, cy={self._cy}"
            )
        else:
            return

    def _on_tracking(self, msg: TrackingResult) -> None:
        """缓存每个对象最新的 TrackingResult，供深度回调批量处理。"""
        obj_name = msg.object_name or "object"
        self._tracking_cache[obj_name] = msg
        self._tracking_cache_time[obj_name] = _time.monotonic()

    def _on_depth(self, msg: Image) -> None:
        """深度帧回调：对所有已缓存跟踪对象统一计算3D位姿，彻底解决多对象丢位姿问题。"""
        # 停止保护：stop 后拒绝处理在途/残留消息，防止缓存被重新填充
        if self._stopped:
            if _time.monotonic() - self._stop_time > self._stop_resume_timeout:
                self._stopped = False
                self.get_logger().info("Object pose auto-resumed (stop timeout elapsed, expecting new session)")
            else:
                return

        if not self._camera_intrinsics_initialized:
            return

        # 清理过期跟踪缓存
        self._prune_tracking_cache()

        if not self._tracking_cache:
            return

        now_mono = _time.monotonic()
        try:
            depth_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding="passthrough")
        except Exception:
            return

        now_ns = self.get_clock().now().nanoseconds
        stamp = msg.header.stamp

        # ── 阶段1: 为所有对象计算当前帧原始三维位置 (raw) ──
        # 收集每个对象的 pos_now，用于后续同帧临近冻结判定
        raw_positions: dict[str, np.ndarray] = {}
        for obj_name, tracking_msg in list(self._tracking_cache.items()):
            if not tracking_msg.tracking_success:
                continue

            xyz_cam = self._get_xyz_from_bbox(tracking_msg.bbox, depth_image, msg.encoding)
            if xyz_cam is None:
                continue

            X_cam, Y_cam, Z_cam = xyz_cam
            camera_frame = msg.header.frame_id
            pos_base = self._transform_point_to_base(X_cam, Y_cam, Z_cam, camera_frame)
            if pos_base is None:
                continue

            raw_positions[obj_name] = np.array(pos_base, dtype=np.float64)

            if self.debug_depth:
                if not hasattr(self, "_debug_log_counter"):
                    self._debug_log_counter = 0
                self._debug_log_counter += 1
                if self._debug_log_counter % 10 == 0:
                    prev = self._last_positions.get(obj_name)
                    prev_str = f"  prev=({prev[0]:.4f},{prev[1]:.4f},{prev[2]:.4f})" if prev is not None else "  prev=None"
                    self.get_logger().info(
                        f"[dbg] cam_frame={camera_frame}  "
                        f"cam=({X_cam:.4f},{Y_cam:.4f},{Z_cam:.4f})  "
                        f"-> base=({raw_positions[obj_name][0]:.4f},{raw_positions[obj_name][1]:.4f},{raw_positions[obj_name][2]:.4f}){prev_str}"
                    )

        # ── 阶段2: 临近距离冻结 + 平滑滤波 (使用同帧 raw vs raw 比较) ──
        for obj_name, pos_now in raw_positions.items():
            freeze_update = False
            # 同帧比较: 若当前物体 pos_now 与同帧任何其他物体距离小于阈值则冻结
            if self.proximity_freeze_distance > 0.0:
                for other_name, other_raw in raw_positions.items():
                    if other_name != obj_name:
                        dist = np.linalg.norm(pos_now - other_raw)
                        if dist < self.proximity_freeze_distance:
                            freeze_update = True
                            break

            if freeze_update:
                # 触发冻结: 丢弃 pos_now，沿用最近一次有效平滑位置
                if obj_name in self._last_positions:
                    pos_smooth = self._last_positions[obj_name]
                else:
                    # 首次出现且冻结 (极端情况): 仍写入 pos_now 避免永远无位姿
                    pos_smooth = update_object_cache(
                        object_name=obj_name,
                        current_position=pos_now,
                        now_ns=now_ns,
                        alpha=self.position_smoothing_alpha,
                        last_positions=self._last_positions,
                        last_update_ns=self._object_last_stamp,
                    )
                self._object_last_stamp[obj_name] = now_ns

                if self.debug_freeze:
                    if not hasattr(self, "_freeze_log_counter"):
                        self._freeze_log_counter = 0
                    self._freeze_log_counter += 1
                    if self._freeze_log_counter % 30 == 0:
                        self.get_logger().info(
                            f"[{obj_name}] Proximity frozen! (Distance to another object < {self.proximity_freeze_distance}m)"
                        )
            else:
                pos_smooth = update_object_cache(
                    object_name=obj_name,
                    current_position=pos_now,
                    now_ns=now_ns,
                    alpha=self.position_smoothing_alpha,
                    last_positions=self._last_positions,
                    last_update_ns=self._object_last_stamp,
                )

            if self.debug_depth and self._debug_log_counter % 10 == 0:
                self.get_logger().info(
                    f"[dbg] smooth: raw=({pos_now[0]:.4f},{pos_now[1]:.4f},{pos_now[2]:.4f})  "
                    f"-> smooth=({pos_smooth[0]:.4f},{pos_smooth[1]:.4f},{pos_smooth[2]:.4f})  "
                    f"alpha={self.position_smoothing_alpha}"
                )

            obj_pose = ObjectPose()
            obj_pose.header.stamp = stamp
            obj_pose.header.frame_id = self.base_frame
            obj_pose.item = obj_name
            obj_pose.pose.position.x = float(pos_smooth[0])
            obj_pose.pose.position.y = float(pos_smooth[1])
            obj_pose.pose.position.z = float(pos_smooth[2])

            obj_pose.pose.orientation.x = 0.0
            obj_pose.pose.orientation.y = 0.0
            obj_pose.pose.orientation.z = 0.0
            obj_pose.pose.orientation.w = 1.0

            self._object_poses[obj_name] = obj_pose

        # 剔除超时未更新的物体（新一批跟踪时旧物体会自动消失）
        timeout_ns = int(self.pose_cache_timeout * 1e9)
        prune_timeout(
            object_poses=self._object_poses,
            last_update_ns=self._object_last_stamp,
            last_positions=self._last_positions,
            now_ns=now_ns,
            timeout_ns=timeout_ns,
        )

        # 发布当前所有已跟踪物体的 ObjectPoseArray（每个同步周期限发一次）
        if now_ns - self._last_pub_ns >= self._pub_interval_ns:
            arr = ObjectPoseArray()
            arr.header.stamp = stamp
            arr.header.frame_id = self.base_frame
            for pose in self._object_poses.values():
                pose.header.stamp = stamp
                arr.objects.append(pose)
            self.pose_pub.publish(arr)
            self._last_pub_ns = now_ns

        if not hasattr(self, "_first_publish_logged"):
            self.get_logger().info(
                f"Publishing /object_pose/target (frame_id={arr.header.frame_id}, "
                f"objects={list(self._object_poses.keys())})"
            )
            self._first_publish_logged = True

        # 缓存中的位姿已统一在 base_frame 下，直接发布物体 TF
        for pose in self._object_poses.values():
            self._publish_object_tf(pose)

    def _prune_tracking_cache(self) -> None:
        """清理过期的跟踪缓存条目（超时未更新的对象）。"""
        now = _time.monotonic()
        stale = [name for name, t in self._tracking_cache_time.items()
                 if now - t > self._tracking_cache_timeout]
        for name in stale:
            self._tracking_cache.pop(name, None)
            self._tracking_cache_time.pop(name, None)

    #--------------------------------核心逻辑函数--------------------------------

    # --- Helpers ---

    def _get_xyz_from_bbox(self,
                        bbox,
                        depth_image: np.ndarray,
                        encoding: str,
        ) -> tuple[float, float, float] | None:
        """给定 bbox，使用改进的 K-Means 前景分离和 3D 质心算法提取相机坐标系下 (X,Y,Z)。"""
        if depth_image is None:
            return None

        if None in (self._fx, self._fy, self._cx, self._cy) or self._fx == 0.0 or self._fy == 0.0:
            return None

        u = float(bbox.center.position.x)
        v = float(bbox.center.position.y)
        w = float(bbox.size_x)
        h = float(bbox.size_y)

        # 调用新的 3D 质心计算算法
        xyz_cam = get_robust_3d_centroid(
            depth_image=depth_image,
            encoding=encoding,
            cx_box=u,
            cy_box=v,
            box_width=w,
            box_height=h,
            depth_min=self.depth_min,
            depth_max=self.depth_max,
            roi_shrink=self.depth_roi_shrink,
            fx=float(self._fx),
            fy=float(self._fy),
            cx_cam=float(self._cx),
            cy_cam=float(self._cy),
            depth_percentile=self.depth_percentile,
            debug=self.debug_depth,
        )

        if xyz_cam is None:
            return None

        X_cam, Y_cam, Z_cam = xyz_cam

        if self.debug_depth:
            if not hasattr(self, "_track_log_counter"):
                self._track_log_counter = 0
            self._track_log_counter += 1
            if self._track_log_counter % 30 == 0:
                self.get_logger().info(
                    f"get XYZ=({X_cam:.3f}, {Y_cam:.3f}, {Z_cam:.3f}) m"
                )

        return X_cam, Y_cam, Z_cam

    def _publish_camera_extrinsic_tf(self) -> None:
        """发布相机外参静态 TF。

        若指定了 calibration_json 参数（且文件存在）：
          发布 base_link → camera_link（来自手眼标定结果）
        否则：
          保持向后兼容，发布旧的 mic_link → camera_link（硬编码）。
        """
        import json as _json
        import os

        json_path = self._calibration_json
        if json_path and os.path.exists(json_path):
            try:
                with open(json_path) as f:
                    calib = _json.load(f)

                cam_frame = self.camera_frame  # configurable, e.g. 'depth_camera_link' for Kinect

                t = TransformStamped()
                t.header.stamp = self.get_clock().now().to_msg()
                t.header.frame_id = self.base_frame
                t.child_frame_id = cam_frame

                t.transform.translation.x = calib["position"][0]
                t.transform.translation.y = calib["position"][1]
                t.transform.translation.z = calib["position"][2]
                t.transform.rotation.x = calib["orientation"][0]
                t.transform.rotation.y = calib["orientation"][1]
                t.transform.rotation.z = calib["orientation"][2]
                t.transform.rotation.w = calib["orientation"][3]

                self.static_tf_broadcaster.sendTransform(t)
                self.get_logger().info(
                    f"Loaded calibration from '{json_path}'\n"
                    f"  → Published static TF {self.base_frame} → {cam_frame}\n"
                    f"  → Position: {calib['position']}\n"
                    f"  → Orientation: {calib['orientation']}"
                )
                return
            except Exception as e:
                self.get_logger().error(
                    f"Failed to load calibration JSON '{json_path}': {e}\n"
                    "Falling back to hardcoded mic_link → camera_link."
                )

        # ── Fallback: 旧的硬编码 mic_link → camera_link ──────────────
        self.get_logger().warning(
            "No calibration JSON provided. "
            "Using hardcoded mic_link → camera_link (legacy)."
        )
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = "mic_link"
        t.child_frame_id = "camera_link"

        t.transform.translation.x = -0.047276366
        t.transform.translation.y = -0.031244288
        t.transform.translation.z = -0.027329229

        t.transform.rotation.x = 0.0
        t.transform.rotation.y = -0.8660254
        t.transform.rotation.z = 0.0
        t.transform.rotation.w = 0.499

        self.static_tf_broadcaster.sendTransform(t)
        self.get_logger().info("Published static TF mic_link → camera_link (legacy).")

    
    #将相机坐标系下的点转换到基座系

    def _transform_point_to_base(
        self,
        x_cam: float,
        y_cam: float,
        z_cam: float,
        camera_frame: str,
    ) -> tuple[float, float, float] | None:
        p = PointStamped()
        # stamp=0：按 tf2 约定使用当前 buffer 中“最新可用”变换，避免深度图时间戳领先于链路上 TF 导致外推失败
        p.header.stamp = Time(seconds=0, nanoseconds=0).to_msg()
        p.header.frame_id = camera_frame
        p.point.x = float(x_cam)
        p.point.y = float(y_cam)
        p.point.z = float(z_cam)
        try:
            p_base = self.tf_buffer.transform(
                p,
                self.base_frame,
                timeout=Duration(seconds=0.1),
            )
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warning(
                f"TF transform failed: {camera_frame} -> {self.base_frame}: {exc}"
            )
            return None
        return (p_base.point.x, p_base.point.y, p_base.point.z)

    def _timer_publish_object_tfs(self) -> None:
        """定时回调：将缓存中所有物体（且位姿在 base_frame 下）发布到 TF（时间戳与 ObjectPose 一致，即深度帧）。"""
        for pose in self._object_poses.values():
            t = TransformStamped()
            t.header.stamp = pose.header.stamp
            t.header.frame_id = pose.header.frame_id
            t.child_frame_id = pose.item
            t.transform.translation.x = pose.pose.position.x
            t.transform.translation.y = pose.pose.position.y
            t.transform.translation.z = pose.pose.position.z
            t.transform.rotation.x = pose.pose.orientation.x
            t.transform.rotation.y = pose.pose.orientation.y
            t.transform.rotation.z = pose.pose.orientation.z
            t.transform.rotation.w = pose.pose.orientation.w
            self.tf_broadcaster.sendTransform(t)

    def _publish_object_tf(self, obj_pose: ObjectPose) -> None:
        """向 TF 树发布一条物体位姿变换（眼在外：相机固定，物体位姿已在 base_frame 下）。

        parent = base_frame（如 base_link），child = obj_pose.item（物体名），
        translation = 物体在 base_frame 下的位置。        时间戳与 ObjectPose / 深度帧一致。
        """
        t = TransformStamped()
        t.header.stamp = obj_pose.header.stamp
        t.header.frame_id = obj_pose.header.frame_id
        t.child_frame_id = obj_pose.item

        t.transform.translation.x = obj_pose.pose.position.x
        t.transform.translation.y = obj_pose.pose.position.y
        t.transform.translation.z = obj_pose.pose.position.z

        t.transform.rotation.x = obj_pose.pose.orientation.x
        t.transform.rotation.y = obj_pose.pose.orientation.y
        t.transform.rotation.z = obj_pose.pose.orientation.z
        t.transform.rotation.w = obj_pose.pose.orientation.w

        self.tf_broadcaster.sendTransform(t)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ObjectPoseNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as exc:  # noqa: BLE001
        node.get_logger().error(f"Node error: {exc}")
    finally:
        try:
            node.destroy_node()
        except Exception:  # noqa: BLE001
            pass
        try:
            rclpy.shutdown()
        except Exception:  # noqa: BLE001
            pass


if __name__ == "__main__":
    main()
