import logging
import gc
import time
import uuid
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass, field
from typing import Optional

import numpy as np
import cv2
import torch
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, HistoryPolicy, ReliabilityPolicy
from sensor_msgs.msg import Image, CameraInfo
from cv_bridge import CvBridge
from tf2_ros import Buffer, TransformListener
from scipy.spatial.transform import Rotation as R

from magpie_interfaces.srv import InitFoundationPose
from magpie_interfaces.msg import ObjectPoseArray, ObjectPose

from .fp_client import FoundationPoseClient, ServiceError
from .samhq_client import SamHqClient
from .cutie_engine import CutieEngine
from .hunyuan3d_client import Hunyuan3DClient
from .glb_utils import (make_rgba_bytes, resolve_mesh, save_mesh_cache,
                         glb_to_obj, estimate_real_size, scale_mesh)

logger = logging.getLogger(__name__)


@dataclass
class ObjectSession:
    object_name: str
    mesh_path: str
    fp_host: FoundationPoseClient
    cutie: CutieEngine
    cutie_last_mask: Optional[np.ndarray] = None
    cutie_last_pos: Optional[np.ndarray] = None
    cutie_pos_at_last_fp: Optional[np.ndarray] = None
    fp_pending: bool = False
    last_fp_fired: float = 0.0
    last_fp_pose: Optional[np.ndarray] = None
    bbox_dims: Optional[list] = None
    fp_divergence_count: int = 0
    fp_track_count: int = 0


def mask_to_camera_point(mask: np.ndarray, depth_mm: np.ndarray,
                         K: np.ndarray) -> Optional[np.ndarray]:
    ys, xs = np.where(mask > 0)
    if len(xs) == 0:
        return None
    cx, cy = float(np.median(xs)), float(np.median(ys))

    r = max(5, int(np.sqrt(len(xs)) * 0.05))
    y0, y1 = max(0, int(cy) - r), min(depth_mm.shape[0], int(cy) + r)
    x0, x1 = max(0, int(cx) - r), min(depth_mm.shape[1], int(cx) + r)
    patch = depth_mm[y0:y1, x0:x1]
    valid = patch[patch > 0]
    if len(valid) < 5:
        return None
    z_m = np.median(valid) / 1000.0
    x = (cx - K[0, 2]) * z_m / K[0, 0]
    y = (cy - K[1, 2]) * z_m / K[1, 1]
    return np.array([x, y, z_m], dtype=np.float64)


class FoundationPoseCoordinator(Node):

    def __init__(self):
        super().__init__("foundation_pose_coordinator")

        self.declare_parameter("samhq_url", "http://192.168.10.242:9003")
        self.declare_parameter("fp_address", "tcp://192.168.10.242:5555")
        self.declare_parameter("fp_interval", 0.2)
        self.declare_parameter("fp_divergence_threshold_m", 0.15)
        self.declare_parameter("fp_divergence_max_count", 8)
        self.declare_parameter("fp_register_timeout_ms", 60000)
        self.declare_parameter("fp_register_iterations", 10)
        self.declare_parameter("hunyuan3d_url", "http://192.168.10.242:18081")
        self.declare_parameter("hunyuan3d_timeout", 600.0)
        self.declare_parameter("cutie_seg_threshold", 0.1)
        self.declare_parameter("cutie_max_internal_size", 480)
        self.declare_parameter("cutie_fast", False)
        self.declare_parameter("debug_timing", False)
        self.declare_parameter("debug_display", True)
        self.declare_parameter("depth_min_valid_pixels", 5)
        self.declare_parameter("camera_frame", "rgb_camera_link")
        self.declare_parameter("color_topic", "/camera/color/image_raw")
        self.declare_parameter("depth_topic", "/camera/depth/image_raw")
        self.declare_parameter("camera_info_topic", "/camera/color/camera_info")
        self.declare_parameter("target_topic", "/object_pose/target")
        self.declare_parameter("cutie_pose_topic", "/object_pose/cutie_pos")
        self.declare_parameter("debug_mask_topic", "/foundation_pose/debug_mask")
        self.declare_parameter("debug_fp_bbox_topic", "/foundation_pose/debug_fp_bbox")
        self.declare_parameter("gravity_snap", True)
        self.declare_parameter("gravity_frame", "base_link")
        self.declare_parameter("gravity_direction", [0.0, 0.0, 1.0])
        self.declare_parameter("gravity_snap_threshold_deg", 30.0)
        self.declare_parameter("fp_warmup_ping_retries", 20)
        self.declare_parameter("fp_warmup_ping_interval", 3.0)

        self._samhq_url = self.get_parameter("samhq_url").value
        self._fp_addr = self.get_parameter("fp_address").value
        self._fp_interval = self.get_parameter("fp_interval").value
        self._fp_divergence_threshold = self.get_parameter("fp_divergence_threshold_m").value
        self._fp_divergence_max = int(self.get_parameter("fp_divergence_max_count").value)
        self._fp_register_timeout = self.get_parameter("fp_register_timeout_ms").value
        self._fp_register_iterations = int(self.get_parameter("fp_register_iterations").value)
        self._cutie_threshold = self.get_parameter("cutie_seg_threshold").value
        self._cutie_max_internal_size = int(self.get_parameter("cutie_max_internal_size").value)
        self._cutie_fast = self.get_parameter("cutie_fast").value
        self._debug_timing = self.get_parameter("debug_timing").value
        self._debug_display = self.get_parameter("debug_display").value
        self.get_logger().info(f"cutie_max_internal_size={self._cutie_max_internal_size}")
        self._depth_min_valid = self.get_parameter("depth_min_valid_pixels").value
        self._camera_frame = self.get_parameter("camera_frame").value
        self._gravity_snap = self.get_parameter("gravity_snap").value
        self._gravity_frame = self.get_parameter("gravity_frame").value
        self._gravity_dir = np.array(
            self.get_parameter("gravity_direction").value, dtype=np.float64)
        self._gravity_snap_threshold = np.deg2rad(
            self.get_parameter("gravity_snap_threshold_deg").value)
        self._fp_warmup_ping_retries = self.get_parameter("fp_warmup_ping_retries").value
        self._fp_warmup_ping_interval = self.get_parameter("fp_warmup_ping_interval").value

        self._cam_K: Optional[np.ndarray] = None
        self._latest_rgb: Optional[np.ndarray] = None
        self._latest_depth: Optional[np.ndarray] = None
        self._latest_rgb_header = None
        self._bridge = CvBridge()

        self._sessions: dict[str, ObjectSession] = {}
        self._samhq = SamHqClient(self._samhq_url)
        self._hunyuan3d = Hunyuan3DClient(
            self.get_parameter("hunyuan3d_url").value,
            self.get_parameter("hunyuan3d_timeout").value,
            ros_logger=self.get_logger())
        self._fp_executor = ThreadPoolExecutor(max_workers=4)

        qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                         history=HistoryPolicy.KEEP_LAST, depth=5)

        self.create_subscription(Image, self.get_parameter("color_topic").value,
                                 self._on_color, qos)
        self.create_subscription(Image, self.get_parameter("depth_topic").value,
                                 self._on_depth, qos)
        self.create_subscription(CameraInfo, self.get_parameter("camera_info_topic").value,
                                 self._on_camera_info, qos)

        self._init_srv = self.create_service(
            InitFoundationPose, "/foundation_pose/init", self._init_callback)

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        self._target_pub = self.create_publisher(
            ObjectPoseArray, self.get_parameter("target_topic").value, 10)
        self._cutie_pub = self.create_publisher(
            ObjectPoseArray, self.get_parameter("cutie_pose_topic").value, 10)

        self._debug_pub = self.create_publisher(
            Image, self.get_parameter("debug_mask_topic").value, 1)
        self._debug_fp_bbox_pub = self.create_publisher(
            Image, self.get_parameter("debug_fp_bbox_topic").value, 1)

        self._processing = False
        self._new_frame = False
        self._process_timer = self.create_timer(0.033, self._on_timer)

        if torch.cuda.is_available():
            self.get_logger().info(
                f"FoundationPoseCoordinator started. "
                f"GPU: allocated={torch.cuda.memory_allocated()/1024**3:.2f}G "
                f"reserved={torch.cuda.memory_reserved()/1024**3:.2f}G")
        else:
            self.get_logger().info("FoundationPoseCoordinator started")

    def _on_camera_info(self, msg: CameraInfo):
        if self._cam_K is not None:
            return
        self._cam_K = np.array(msg.k, dtype=np.float64).reshape(3, 3)
        self.get_logger().info(f"K cached from {msg.header.frame_id}")

    def _on_color(self, msg: Image):
        self._latest_rgb = self._bridge.imgmsg_to_cv2(msg, "bgr8")
        self._latest_rgb_header = msg.header
        self._new_frame = True

    def _on_depth(self, msg: Image):
        self._latest_depth = self._bridge.imgmsg_to_cv2(msg, desired_encoding=msg.encoding)
        if msg.encoding in ("32FC1",):
            self._latest_depth = (self._latest_depth * 1000.0).astype(np.uint16)

    def _on_timer(self):
        if self._processing or not self._new_frame:
            return
        self._new_frame = False
        self._processing = True
        try:
            self._process_frame()
        finally:
            self._processing = False

    def _process_frame(self):
        t0 = time.perf_counter()
        if self._latest_rgb is None or self._latest_depth is None:
            return
        if self._cam_K is None:
            return
        if not self._sessions:
            return

        rgb = self._latest_rgb
        depth = self._latest_depth
        K = self._cam_K
        stamp = self._latest_rgb_header.stamp

        t_cutie_total = 0.0
        t_post_total = 0.0
        dead = []
        for sid, sess in list(self._sessions.items()):
            if not sess.cutie.is_initialized:
                dead.append(sid)
                continue

            t_cutie = time.perf_counter()
            try:
                mask = sess.cutie.track(rgb)
            except RuntimeError as e:
                self.get_logger().warn(f"Cutie track failed: {e}", throttle_duration_sec=5.0)
                mask = None
                if "out of memory" in str(e).lower() or "OOM" in str(e):
                    if torch.cuda.is_available():
                        alloc = torch.cuda.memory_allocated() / 1024**3
                        reserved = torch.cuda.memory_reserved() / 1024**3
                        self.get_logger().error(
                            f"OOM for {sess.object_name} "
                            f"({alloc:.2f}G alloc / {reserved:.2f}G reserv), "
                            f"resetting Cutie",
                            throttle_duration_sec=5.0)
                    try:
                        sess.cutie.reset()
                        if torch.cuda.is_available():
                            torch.cuda.empty_cache()
                    except Exception:
                        pass
            except Exception as e:
                self.get_logger().warn(f"Cutie track failed: {e}", throttle_duration_sec=5.0)
                mask = None
            t_cutie_total += time.perf_counter() - t_cutie

            t_post = time.perf_counter()
            if mask is not None and mask.sum() > self._depth_min_valid:
                sess.cutie_last_mask = mask
                P_cam = mask_to_camera_point(mask, depth, K)
                if P_cam is not None:
                    sess.cutie_last_pos = P_cam
                    fp_rot = sess.last_fp_pose[:3, :3] if sess.last_fp_pose is not None else None
                    self._publish_cutie(sess.object_name, P_cam, stamp,
                                        sess.bbox_dims, orientation=fp_rot)
            t_post_total += time.perf_counter() - t_post

            now = time.monotonic()
            if sess.fp_divergence_count >= self._fp_divergence_max and not sess.fp_pending:
                self.get_logger().warn(
                    f"[{sess.object_name}] FP diverged ({sess.fp_divergence_count}x), "
                    f"triggering re-register")
                sess.fp_pending = True
                sess.fp_divergence_count = 0
                self._fp_executor.submit(
                    self._do_fp_recover, sid, sess, rgb.copy(),
                    depth.copy(), K.copy(), stamp, sess.cutie_last_mask.copy()
                    if sess.cutie_last_mask is not None else None)
            elif (not sess.fp_pending and
                    now - sess.last_fp_fired >= self._fp_interval):
                sess.fp_pending = True
                sess.last_fp_fired = now
                cutie_snap = sess.cutie_last_pos.copy() if sess.cutie_last_pos is not None else None
                if sess.fp_track_count % 30 == 0:
                    self.get_logger().info(
                        f"[{sess.object_name}] FP track #{sess.fp_track_count} "
                        f"(cutie_snap={'yes' if cutie_snap is not None else 'no'})")
                sess.fp_track_count += 1
                self._fp_executor.submit(
                    self._do_fp_track, sid, sess, rgb.copy(),
                    depth.copy(), K.copy(), stamp, cutie_snap)

        t_debug = time.perf_counter()
        if self._debug_display:
            self._publish_debug_mask(rgb, stamp)
            self._publish_debug_fp_bbox(rgb, stamp)
        t_debug = time.perf_counter() - t_debug
        for sid in dead:
            self._remove_session(sid)

        if self._debug_timing:
            t_total = time.perf_counter() - t0
            self._frame_count = getattr(self, "_frame_count", 0) + 1
            if self._frame_count % 30 == 0:
                self.get_logger().info(
                    f"frame #{self._frame_count} total={t_total*1e3:.1f}ms "
                    f"cutie={t_cutie_total*1e3:.1f}ms post={t_post_total*1e3:.1f}ms "
                    f"debug={t_debug*1e3:.1f}ms")

    # ------------------------------------------------------------
    #  FP async tracking
    # ------------------------------------------------------------

    def _do_fp_track(self, sid: str, sess: ObjectSession,
                     rgb: np.ndarray, depth: np.ndarray,
                     K: np.ndarray, stamp,
                     cutie_snapshot: Optional[np.ndarray] = None):
        t0 = time.perf_counter()
        cutie_now = cutie_snapshot
        init_pose = None
        if sess.last_fp_pose is not None and sess.cutie_pos_at_last_fp is not None \
                and cutie_now is not None:
            delta = cutie_now - sess.cutie_pos_at_last_fp
            init_pose = sess.last_fp_pose.copy()
            init_pose[:3, 3] += delta

        try:
            result = sess.fp_host.track_one(
                sid, K, rgb, depth, init_pose)
        except Exception as e:
            self.get_logger().error(f"[{sess.object_name}] FP track_one error: {e}", throttle_duration_sec=5.0)
            result = None

        if result is not None:
            sess.last_fp_pose = result
            sess.cutie_pos_at_last_fp = cutie_now
            timing = getattr(sess.fp_host, "_last_timing", {})
            self.get_logger().info(
                f"[{sess.object_name}] FP track_one total={timing.get('total_ms', 0):.0f}ms "
                f"encode={timing.get('encode_ms', 0):.0f}ms "
                f"zmq(net+infer)={timing.get('zmq_ms', 0):.0f}ms")
            self._publish_target(sess.object_name, result, stamp,
                                 sess.bbox_dims)
            if cutie_now is not None:
                fp_pos = result[:3, 3]
                dist = np.linalg.norm(fp_pos - cutie_now)
                if dist > self._fp_divergence_threshold:
                    sess.fp_divergence_count += 1
                else:
                    sess.fp_divergence_count = max(0, sess.fp_divergence_count - 1)

        sess.fp_pending = False

    def _do_fp_recover(self, sid: str, sess: ObjectSession,
                       rgb: np.ndarray, depth: np.ndarray,
                       K: np.ndarray, stamp,
                       mask: Optional[np.ndarray]):
        try:
            depth_mm = depth.astype(np.uint16)
            pose, _ = sess.fp_host.register(
                sid, sess.mesh_path, K, rgb, depth_mm, mask,
                register_iterations=self._fp_register_iterations)
            sess.last_fp_pose = pose
            sess.cutie_pos_at_last_fp = sess.cutie_last_pos
            sess.fp_divergence_count = 0
            self._publish_target(sess.object_name, pose, stamp,
                                 sess.bbox_dims)
            self.get_logger().info(f"[{sess.object_name}] FP re-register succeeded")
        except Exception as e:
            self.get_logger().warn(f"[{sess.object_name}] FP re-register failed: {e}")
        finally:
            sess.fp_pending = False

    # ------------------------------------------------------------
    #  Init service
    # ------------------------------------------------------------

    def _init_callback(self, request, response):
        rgb = self._latest_rgb
        depth = self._latest_depth
        K = self._cam_K
        if rgb is None or depth is None or K is None:
            response.success = False
            response.message = "camera not ready (no frames yet)"
            return response

        depth_mm_val = depth.astype(np.uint16)
        names = list(request.object_names)
        bboxes = list(request.bboxes_xywh)
        n = len(names)

        if len(bboxes) != 4 * n:
            response.success = False
            response.message = f"mismatch: names={n}, bboxes={len(bboxes)//4}"
            return response

        for sid in list(self._sessions.keys()):
            self._remove_session(sid)

        for i in range(n):
            name = names[i]
            bbox_xywh = bboxes[i * 4:i * 4 + 4]

            self.get_logger().info(f"[{name}] starting init pipeline...")

            # 1. SAM-HQ
            try:
                mask = self._samhq.segment(rgb, bbox_xywh)
            except Exception as e:
                self.get_logger().warn(f"[{name}] SAM-HQ failed: {e}")
                continue

            # 2. Resolve mesh (dual-key cache: name + content hash)
            try:
                rgba_bytes = make_rgba_bytes(rgb, mask)
                mesh_path, dims, cache_hit = resolve_mesh(rgba_bytes, name)

                if not cache_hit:
                    self.get_logger().info(f"[{name}] generating mesh (Hunyuan3D)...")
                    glb_bytes = self._hunyuan3d.generate_with_progress(rgba_bytes)
                    if glb_bytes is None:
                        self.get_logger().warn(f"[{name}] Hunyuan3D failed")
                        continue
                    dims = glb_to_obj(glb_bytes, mesh_path)

                # 2.5 Scale mesh to real-world size (Hunyuan3D normalises to ~2m)
                real_size = estimate_real_size(mask, depth_mm_val, K)
                self.get_logger().info(
                    f"[{name}] estimated real object size: {real_size:.3f}m")
                dims = scale_mesh(mesh_path, real_size)

            except Exception as e:
                self.get_logger().warn(f"[{name}] mesh generation failed: {e}")
                continue

            # Save/re-save cache with corrected dims
            try:
                save_mesh_cache(rgba_bytes, name, mesh_path, dims)
            except Exception:
                pass

            # 3. FP register (wait for server to be ready first)
            sid = uuid.uuid4().hex[:12]

            fp = FoundationPoseClient(self._fp_addr, self._fp_register_timeout)
            fp_ready = False
            for attempt in range(self._fp_warmup_ping_retries):
                try:
                    if fp.ping():
                        self.get_logger().info(
                            f"[{name}] FP server ready after {attempt + 1} ping(s)")
                        fp_ready = True
                        break
                except Exception:
                    pass
                self.get_logger().info(
                    f"[{name}] waiting for FP server... ({attempt + 1}/{self._fp_warmup_ping_retries})",
                    throttle_duration_sec=5)
                time.sleep(self._fp_warmup_ping_interval)
            if not fp_ready:
                fp.close()
                self.get_logger().warn(
                    f"[{name}] FP server not reachable after {self._fp_warmup_ping_retries} pings")
                continue

            try:
                pose, _ = fp.register(sid, mesh_path, K, rgb, depth_mm_val, mask,
                                       register_iterations=self._fp_register_iterations)
            except Exception as e:
                self.get_logger().warn(f"[{name}] FP register failed: {e}")
                fp.close()
                continue

            # 4. Cutie initialize
            def _gpu_mem():
                if not torch.cuda.is_available():
                    return "N/A"
                alloc = torch.cuda.memory_allocated() / 1024**3
                reserved = torch.cuda.memory_reserved() / 1024**3
                return f"{alloc:.2f}G allocated / {reserved:.2f}G reserved"

            self.get_logger().info(f"[{name}] GPU before Cutie init: {_gpu_mem()}")
            cutie = CutieEngine(seg_threshold=self._cutie_threshold,
                                 max_internal_size=self._cutie_max_internal_size,
                                 fast=self._cutie_fast)
            try:
                cutie.initialize(rgb, mask)
            except Exception as e:
                self.get_logger().warn(f"[{name}] Cutie init failed: {e}")
                fp.close()
                fp.reset(sid)
                continue
            self.get_logger().info(f"[{name}] GPU after Cutie init: {_gpu_mem()}")

            sess = ObjectSession(
                object_name=name,
                mesh_path=mesh_path,
                fp_host=fp,
                cutie=cutie,
                last_fp_pose=pose,
                bbox_dims=dims,
            )
            self._sessions[sid] = sess

            self._publish_target(name, pose,
                                 self._latest_rgb_header.stamp
                                 if self._latest_rgb_header else None,
                                 dims)
            response.init_poses.extend(pose.flatten().tolist())
            response.session_ids.append(sid)
            self.get_logger().info(f"[{name}] init complete")

        response.success = len(response.session_ids) > 0
        response.message = f"initialized {len(response.session_ids)}/{n} objects"
        self.get_logger().info(response.message)
        return response

    # ------------------------------------------------------------
    #  Publishing
    # ------------------------------------------------------------

    def _get_cam_to_gravity_rot(self) -> Optional[np.ndarray]:
        try:
            t = self._tf_buffer.lookup_transform(
                self._gravity_frame, self._camera_frame, rclpy.time.Time())
            q = t.transform.rotation
            return R.from_quat(
                [q.x, q.y, q.z, q.w]).as_matrix().astype(np.float64).T
        except Exception:
            return None

    def _apply_gravity_snap(self, pose_4x4: np.ndarray) -> np.ndarray:
        R_cam_to_grav = self._get_cam_to_gravity_rot()
        if R_cam_to_grav is None:
            return pose_4x4

        R_obj_in_cam = pose_4x4[:3, :3]
        R_obj_in_grav = R_cam_to_grav @ R_obj_in_cam

        g = self._gravity_dir / np.linalg.norm(self._gravity_dir)

        best_idx = None
        best_dot = -1.0
        for i in range(3):
            d = abs(np.dot(R_obj_in_grav[:, i], g))
            if d > best_dot:
                best_dot = d
                best_idx = i

        deviation = np.arccos(np.clip(best_dot, 0.0, 1.0))
        if deviation > self._gravity_snap_threshold:
            return pose_4x4

        obj_up = R_obj_in_grav[:, best_idx]
        sign = 1.0 if np.dot(obj_up, g) > 0 else -1.0

        v = np.cross(obj_up, sign * g)
        s = np.linalg.norm(v)
        c = np.dot(obj_up, sign * g)
        if s < 1e-10:
            return pose_4x4

        vx = np.array([[0, -v[2], v[1]],
                       [v[2], 0, -v[0]],
                       [-v[1], v[0], 0]])
        R_correction = np.eye(3) + vx + vx @ vx * (1 - c) / (s * s)

        R_obj_in_grav_corrected = R_correction @ R_obj_in_grav
        R_obj_in_cam_corrected = R_cam_to_grav.T @ R_obj_in_grav_corrected

        result = pose_4x4.copy()
        result[:3, :3] = R_obj_in_cam_corrected
        return result

    def _publish_target(self, name: str, pose_4x4: np.ndarray, stamp,
                        bbox_dims: Optional[list] = None):
        if self._gravity_snap:
            pose_4x4 = self._apply_gravity_snap(pose_4x4)

        msg = ObjectPoseArray()
        msg.header.stamp = stamp if stamp else self.get_clock().now().to_msg()
        msg.header.frame_id = self._camera_frame

        obj = ObjectPose()
        obj.item = name
        obj.pose.position.x = float(pose_4x4[0, 3])
        obj.pose.position.y = float(pose_4x4[1, 3])
        obj.pose.position.z = float(pose_4x4[2, 3])

        q = _rotmat_to_quat(pose_4x4[:3, :3])
        obj.pose.orientation.x = q[0]
        obj.pose.orientation.y = q[1]
        obj.pose.orientation.z = q[2]
        obj.pose.orientation.w = q[3]

        if bbox_dims is not None and len(bbox_dims) >= 3:
            obj.dimensions = [float(bbox_dims[0]), float(bbox_dims[1]),
                              float(bbox_dims[2])]

        msg.objects.append(obj)
        self._target_pub.publish(msg)

    def _publish_cutie(self, name: str, pos_cam: np.ndarray, stamp,
                       bbox_dims: Optional[list] = None,
                       orientation: Optional[np.ndarray] = None):
        msg = ObjectPoseArray()
        msg.header.stamp = stamp
        msg.header.frame_id = self._camera_frame

        obj = ObjectPose()
        obj.item = name
        obj.pose.position.x = float(pos_cam[0])
        obj.pose.position.y = float(pos_cam[1])
        obj.pose.position.z = float(pos_cam[2])
        if orientation is not None:
            q = _rotmat_to_quat(orientation)
            obj.pose.orientation.x = q[0]
            obj.pose.orientation.y = q[1]
            obj.pose.orientation.z = q[2]
            obj.pose.orientation.w = q[3]
        else:
            obj.pose.orientation.x = 0.0
            obj.pose.orientation.y = 0.0
            obj.pose.orientation.z = 0.0
            obj.pose.orientation.w = 1.0

        if bbox_dims is not None and len(bbox_dims) >= 3:
            obj.dimensions = [float(bbox_dims[0]), float(bbox_dims[1]),
                              float(bbox_dims[2])]

        msg.objects.append(obj)
        self._cutie_pub.publish(msg)

    def _publish_debug_mask(self, rgb: np.ndarray, stamp):
        if self._debug_pub.get_subscription_count() == 0:
            return
        if not self._sessions:
            return

        debug = rgb.copy()
        colors = [(0, 255, 0), (255, 0, 0), (0, 0, 255),
                  (255, 255, 0), (255, 0, 255), (0, 255, 255)]

        for i, (sid, sess) in enumerate(self._sessions.items()):
            mask = getattr(sess, 'cutie_last_mask', None)
            if mask is None or mask.sum() == 0:
                continue
            color = colors[i % len(colors)]
            contours, _ = cv2.findContours(
                mask.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            cv2.drawContours(debug, contours, -1, color, 2)
            if contours:
                cnt = max(contours, key=cv2.contourArea)
                x, y, w, h = cv2.boundingRect(cnt)
                cv2.rectangle(debug, (x, y), (x + w, y + h), color, 1)
                cv2.putText(debug, sess.object_name, (x, y - 6),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 2)

        msg = self._bridge.cv2_to_imgmsg(debug, encoding="bgr8")
        msg.header.stamp = stamp
        self._debug_pub.publish(msg)

    def _publish_debug_fp_bbox(self, rgb: np.ndarray, stamp):
        if self._debug_fp_bbox_pub.get_subscription_count() == 0:
            return
        if not self._sessions:
            return

        debug = rgb.copy()
        K = self._cam_K
        colors = [(0, 255, 0), (255, 0, 0), (0, 0, 255),
                  (255, 255, 0), (255, 0, 255), (0, 255, 255)]

        for i, (sid, sess) in enumerate(self._sessions.items()):
            pose = getattr(sess, 'last_fp_pose', None)
            if pose is None:
                continue
            dims = sess.bbox_dims
            if dims is None or len(dims) < 3:
                continue

            dx, dy, dz = dims[0] / 2.0, dims[1] / 2.0, dims[2] / 2.0
            corners = np.array([
                [-dx, -dy, -dz], [dx, -dy, -dz], [dx, dy, -dz], [-dx, dy, -dz],
                [-dx, -dy,  dz], [dx, -dy,  dz], [dx, dy,  dz], [-dx, dy,  dz],
            ], dtype=np.float64)

            R = pose[:3, :3]
            t = pose[:3, 3]
            pts_cam = (R @ corners.T).T + t

            pts_2d = (K @ pts_cam.T).T
            pts_2d = pts_2d[:, :2] / pts_2d[:, 2:3]

            color = colors[i % len(colors)]
            edges = [(0,1),(1,2),(2,3),(3,0), (4,5),(5,6),(6,7),(7,4),
                     (0,4),(1,5),(2,6),(3,7)]
            for a, b in edges:
                pa = tuple(int(x) for x in pts_2d[a])
                pb = tuple(int(x) for x in pts_2d[b])
                cv2.line(debug, pa, pb, color, 2)

            cx, cy = int(pts_2d[:, 0].mean()), int(pts_2d[:, 1].mean())
            cv2.putText(debug, sess.object_name, (cx - 20, cy - 10),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)

        msg = self._bridge.cv2_to_imgmsg(debug, encoding="bgr8")
        msg.header.stamp = stamp
        self._debug_fp_bbox_pub.publish(msg)

    def _remove_session(self, sid: str) -> None:
        sess = self._sessions.pop(sid, None)
        if sess is None:
            return
        try:
            sess.fp_host.close()
        except Exception:
            pass
        try:
            sess.cutie.reset()
        except Exception:
            pass

    def _remove_session_by_name(self, name: str) -> None:
        for sid, sess in list(self._sessions.items()):
            if sess.object_name == name:
                self.get_logger().info(f"[{name}] replacing existing session {sid}")
                self._remove_session(sid)

    def destroy_node(self) -> bool:
        for sess in self._sessions.values():
            try:
                sess.fp_host.close()
            except Exception:
                pass
            try:
                sess.cutie.reset()
            except Exception:
                pass
        self._fp_executor.shutdown(wait=False)
        if torch.cuda.is_available():
            torch.cuda.empty_cache()
        gc.collect()
        return super().destroy_node()


def _rotmat_to_quat(R: np.ndarray) -> tuple:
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


def main(args=None):
    rclpy.init(args=args)
    node = FoundationPoseCoordinator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
