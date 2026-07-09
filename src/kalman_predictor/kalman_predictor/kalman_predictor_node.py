#!/usr/bin/env python3
"""
kalman_predictor_node — 双源异步融合 6D 卡尔曼滤波节点。

输入: /object_pose/target    (FP 6D, 相机系)
      /object_pose/cutie_pos (Cutie 3D, 相机系)
输出: /object_pose/predicted (相机系滤波后 TF→base_link 发布)
"""

import numpy as np
import rclpy
import time as _time
from rclpy.node import Node
from rclpy.qos import QoSProfile, HistoryPolicy, ReliabilityPolicy
from rcl_interfaces.msg import SetParametersResult
from rclpy.parameter import Parameter
from visualization_msgs.msg import Marker, MarkerArray
from magpie_interfaces.srv import StopTracking
from magpie_interfaces.msg import ObjectPoseArray, ObjectPose
from kalman_predictor.kalman6D import Kalman6D


class KalmanPredictorNode(Node):

    def __init__(self):
        super().__init__("kalman_predictor_node")

        self.declare_parameter("lost_timeout_sec", 0.5)
        self.declare_parameter("publish_rate", 30.0)

        self.declare_parameter("q_pos_xy", 1e-3)
        self.declare_parameter("q_pos_z", 1e-3)
        self.declare_parameter("q_vel_xy", 0.1)
        self.declare_parameter("q_vel_z", 0.1)
        self.declare_parameter("r_xy", 5e-3)
        self.declare_parameter("r_z", 1e-2)

        self.declare_parameter("q_rot", 1e-2)
        self.declare_parameter("q_vel_rot", 0.1)
        self.declare_parameter("r_rot", 1e-2)

        self.declare_parameter("r_cutie_xy", 3e-3)
        self.declare_parameter("r_cutie_z", 3e-2)
        self.declare_parameter("q_offset", 1e-6)

        self.declare_parameter("max_jump_dist", 0.15)
        self.declare_parameter("camera_frame", "camera_color_optical_frame")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("target_topic", "/object_pose/target")
        self.declare_parameter("cutie_pose_topic", "/object_pose/cutie_pos")

        self._lost_timeout = self.get_parameter("lost_timeout_sec").value
        self._publish_rate = self.get_parameter("publish_rate").value
        self._q_pos_xy = self.get_parameter("q_pos_xy").value
        self._q_pos_z = self.get_parameter("q_pos_z").value
        self._q_vel_xy = self.get_parameter("q_vel_xy").value
        self._q_vel_z = self.get_parameter("q_vel_z").value
        self._r_xy = self.get_parameter("r_xy").value
        self._r_z = self.get_parameter("r_z").value
        self._q_rot = self.get_parameter("q_rot").value
        self._q_vel_rot = self.get_parameter("q_vel_rot").value
        self._r_rot = self.get_parameter("r_rot").value
        self._r_cutie_xy = self.get_parameter("r_cutie_xy").value
        self._r_cutie_z = self.get_parameter("r_cutie_z").value
        self._q_offset = self.get_parameter("q_offset").value
        self._max_jump = self.get_parameter("max_jump_dist").value
        self._camera_frame = self.get_parameter("camera_frame").value
        self._base_frame = self.get_parameter("base_frame").value

        self.add_on_set_parameters_callback(self._param_callback)

        self._trackers: dict[str, Kalman6D] = {}
        self._last_obs_time: dict[str, float] = {}
        self._last_predict_time: dict[str, float] = {}
        self._observed: set = set()
        self._dims_cache: dict[str, list] = {}
        self._innovation_big_count: dict[str, int] = {}

        self._stopped = False
        self._stop_time = 0.0
        self._stop_resume_timeout = 3.0

        qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                         history=HistoryPolicy.KEEP_LAST, depth=10)

        self.create_subscription(ObjectPoseArray,
                                 self.get_parameter("target_topic").value,
                                 self._on_target, qos)
        self.create_subscription(ObjectPoseArray,
                                 self.get_parameter("cutie_pose_topic").value,
                                 self._on_cutie_pos, qos)

        self._pub = self.create_publisher(ObjectPoseArray,
                                          "/object_pose/predicted", qos)
        self._timer = self.create_timer(1.0 / self._publish_rate, self._timer_cb)

        self._stop_srv = self.create_service(StopTracking, "/kalman/stop",
                                             self._stop_callback)

        self._marker_pub = self.create_publisher(MarkerArray,
                                                 "/object_pose/predicted_markers", qos)

        # TF 缓存 — 初始化时清空，运行时按需查询
        self._tf_buffer = rclpy.time.Time()
        self._last_tf = None

        try:
            from tf2_ros import Buffer, TransformListener
            self._tf_buffer = Buffer()
            self._tf_listener = TransformListener(self._tf_buffer, self)
            self._has_tf = True
        except ImportError:
            self._has_tf = False
            self.get_logger().warn("tf2_ros not available; publishing in camera frame")

        self.get_logger().info(
            f"Kalman Predictor started | rate={self._publish_rate}Hz | "
            f"lost_timeout={self._lost_timeout}s | camera={self._camera_frame}"
        )

    # ------------------------------------------------------------
    #  Service
    # ------------------------------------------------------------

    def _stop_callback(self, request, response):
        count = len(self._trackers)
        self._trackers.clear()
        self._last_obs_time.clear()
        self._last_predict_time.clear()
        self._observed.clear()
        self._stopped = True
        self._stop_time = _time.monotonic()
        response.success = True
        response.message = f"Cleared {count} kalman trackers."
        self.get_logger().info(f"Kalman stop requested. {response.message}")
        return response

    # ------------------------------------------------------------
    #  Parameters
    # ------------------------------------------------------------

    def _param_callback(self, params: list[Parameter]):
        for p in params:
            try:
                setattr(self, f"_{p.name}", p.value)
            except AttributeError:
                pass
            if p.name == "publish_rate":
                self._timer.cancel()
                self._timer = self.create_timer(1.0 / p.value, self._timer_cb)
        return SetParametersResult(successful=True)

    # ------------------------------------------------------------
    #  Subscriptions
    # ------------------------------------------------------------

    def _on_target(self, msg: ObjectPoseArray):
        if self._stopped:
            if _time.monotonic() - self._stop_time > self._stop_resume_timeout:
                self._stopped = False
            else:
                return

        now = self.get_clock().now().nanoseconds * 1e-9

        for obj in msg.objects:
            name = obj.item
            z_pos = np.array([obj.pose.position.x, obj.pose.position.y,
                              obj.pose.position.z], dtype=np.float64)
            z_quat = np.array([obj.pose.orientation.x, obj.pose.orientation.y,
                               obj.pose.orientation.z, obj.pose.orientation.w],
                              dtype=np.float64)

            if name not in self._trackers:
                self._init_new_tracker(name, z_pos, z_quat)
                self._innovation_big_count[name] = 0
            else:
                kf = self._trackers[name]
                dist = np.linalg.norm(z_pos - kf.X[np.array([0, 2, 4])])
                self._check_innovation_recovery(name, kf, dist)
                if dist > self._max_jump:
                    self.get_logger().warning(
                        f"Jump rejected: [{name}] {dist:.3f}m > {self._max_jump}m. "
                        f"Skipping update.",
                        throttle_duration_sec=2.0)
                else:
                    dt = now - self._last_predict_time.get(name, now)
                    if dt > 0.0:
                        kf.predict(dt,
                                   pos_noise_xy=self._q_pos_xy,
                                   pos_noise_z=self._q_pos_z,
                                   vel_noise_xy=self._q_vel_xy,
                                   vel_noise_z=self._q_vel_z,
                                   rot_noise=self._q_rot,
                                   rot_vel_noise=self._q_vel_rot,
                                   offset_noise=self._q_offset)
                    kf.update_6d(z_pos, z_quat,
                                 meas_noise_xy=self._r_xy,
                                 meas_noise_z=self._r_z,
                                 meas_noise_rot=self._r_rot)

            self._last_predict_time[name] = now
            self._last_obs_time[name] = now
            self._observed.add(name)
            if hasattr(obj, 'dimensions') and len(obj.dimensions) >= 3:
                self._dims_cache[name] = list(obj.dimensions)

    def _on_cutie_pos(self, msg: ObjectPoseArray):
        if self._stopped:
            return

        now = self.get_clock().now().nanoseconds * 1e-9

        for obj in msg.objects:
            name = obj.item
            if name not in self._trackers:
                continue
            kf = self._trackers[name]
            z_pos = np.array([obj.pose.position.x, obj.pose.position.y,
                              obj.pose.position.z], dtype=np.float64)

            dist = np.linalg.norm(z_pos - kf.X[np.array([0, 2, 4])])
            self._check_innovation_recovery(name, kf, dist)

            dt = now - self._last_predict_time.get(name, now)
            if dt > 0.0:
                kf.predict(dt,
                           pos_noise_xy=self._q_pos_xy,
                           pos_noise_z=self._q_pos_z,
                           vel_noise_xy=self._q_vel_xy,
                           vel_noise_z=self._q_vel_z,
                           rot_noise=self._q_rot,
                           rot_vel_noise=self._q_vel_rot,
                           offset_noise=self._q_offset)
            kf.update_xyz(z_pos,
                          meas_noise_xy=self._r_cutie_xy,
                          meas_noise_z=self._r_cutie_z)

            self._last_predict_time[name] = now
            self._last_obs_time[name] = now
            self._observed.add(name)
            if hasattr(obj, 'dimensions') and len(obj.dimensions) >= 3:
                self._dims_cache[name] = list(obj.dimensions)

    # ------------------------------------------------------------
    #  Timer — publish predicted
    # ------------------------------------------------------------

    def _timer_cb(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        stamp = self.get_clock().now().to_msg()

        arr = ObjectPoseArray()
        arr.header.stamp = stamp

        camera_tf = self._lookup_tf(stamp)
        if camera_tf is not None:
            arr.header.frame_id = self._base_frame
        else:
            arr.header.frame_id = self._camera_frame

        marker_arr = MarkerArray()
        to_remove = []

        for name, kf in list(self._trackers.items()):
            time_since_obs = now - self._last_obs_time.get(name, now)
            if time_since_obs > self._lost_timeout:
                to_remove.append(name)
                continue

            if name not in self._observed:
                dt_predict = now - self._last_predict_time.get(name, now)
                if dt_predict > 0.0:
                    kf.predict(dt_predict,
                               pos_noise_xy=self._q_pos_xy,
                               pos_noise_z=self._q_pos_z,
                               vel_noise_xy=self._q_vel_xy,
                               vel_noise_z=self._q_vel_z,
                               rot_noise=self._q_rot,
                               rot_vel_noise=self._q_vel_rot,
                               offset_noise=self._q_offset)
                    self._last_predict_time[name] = now

            pos_cam, quat_cam = kf.get_state()

            if camera_tf is not None:
                pos_out, quat_out = self._transform(camera_tf, pos_cam, quat_cam)
            else:
                pos_out, quat_out = pos_cam, quat_cam

            obj_pose = ObjectPose()
            obj_pose.header.stamp = stamp
            obj_pose.header.frame_id = arr.header.frame_id
            obj_pose.item = name
            obj_pose.pose.position.x = float(pos_out[0])
            obj_pose.pose.position.y = float(pos_out[1])
            obj_pose.pose.position.z = float(pos_out[2])
            obj_pose.pose.orientation.x = float(quat_out[0])
            obj_pose.pose.orientation.y = float(quat_out[1])
            obj_pose.pose.orientation.z = float(quat_out[2])
            obj_pose.pose.orientation.w = float(quat_out[3])

            if name in self._dims_cache:
                dims = self._dims_cache[name]
                obj_pose.dimensions = [float(dims[0]), float(dims[1]), float(dims[2])]

            arr.objects.append(obj_pose)

            marker = Marker()
            marker.header = arr.header
            marker.ns = "kalman_prediction"
            marker.id = abs(hash(name)) % 2147483647
            marker.type = Marker.SPHERE
            marker.action = Marker.ADD
            marker.pose = obj_pose.pose
            marker.scale.x = marker.scale.y = marker.scale.z = 0.1
            marker.color.r = 0.0; marker.color.g = 1.0; marker.color.b = 0.0
            marker.color.a = 0.8
            marker.lifetime.sec = int(self._lost_timeout) + 1
            marker_arr.markers.append(marker)

        for name in to_remove:
            dm = Marker()
            dm.header = arr.header
            dm.ns = "kalman_prediction"
            dm.id = abs(hash(name)) % 2147483647
            dm.action = Marker.DELETE
            marker_arr.markers.append(dm)
            self._trackers.pop(name, None)
            self._last_predict_time.pop(name, None)
            self._last_obs_time.pop(name, None)

        if arr.objects:
            self._pub.publish(arr)
        if marker_arr.markers:
            self._marker_pub.publish(marker_arr)

        self._observed.clear()

    # ------------------------------------------------------------
    #  Helpers
    # ------------------------------------------------------------

    def _check_innovation_recovery(self, name: str, kf, dist: float, threshold: float = 0.3):
        cnt = self._innovation_big_count.get(name, 0)
        if dist > threshold:
            cnt = min(cnt + 1, 10)
        else:
            cnt = max(cnt - 1, 0)
        self._innovation_big_count[name] = cnt

        if cnt >= 3:
            inflate = min(10.0, 1.0 + cnt * 3.0)
            kf.P[0, 0] *= inflate; kf.P[2, 2] *= inflate; kf.P[4, 4] *= inflate
            kf.P[1, 1] *= inflate; kf.P[3, 3] *= inflate; kf.P[5, 5] *= inflate
            self.get_logger().info(
                f"[{name}] innovation recovery: {dist:.3f}m x{cnt}, P inflated {inflate:.1f}x",
                throttle_duration_sec=2.0)

    def _init_new_tracker(self, name, z_pos, z_quat):
        self._trackers[name] = Kalman6D(init_pos=z_pos, init_quat=z_quat)
        self._innovation_big_count[name] = 0

    def _lookup_tf(self, stamp):
        if not self._has_tf:
            return None
        try:
            t = self._tf_buffer.lookup_transform(
                self._base_frame, self._camera_frame, stamp,
                timeout=rclpy.duration.Duration(seconds=0.2))
            return t.transform
        except Exception:
            return self._last_tf

    @staticmethod
    def _transform(camera_tf, pos, quat):
        """Apply TF camera→base_link to position and orientation."""
        t = camera_tf.translation
        r = camera_tf.rotation
        pos = np.array([pos[0], pos[1], pos[2], 1.0], dtype=np.float64)

        M = np.eye(4, dtype=np.float64)
        M[0, 0] = 1 - 2*(r.y*r.y + r.z*r.z)
        M[0, 1] = 2*(r.x*r.y - r.z*r.w)
        M[0, 2] = 2*(r.x*r.z + r.y*r.w)
        M[0, 3] = t.x
        M[1, 0] = 2*(r.x*r.y + r.z*r.w)
        M[1, 1] = 1 - 2*(r.x*r.x + r.z*r.z)
        M[1, 2] = 2*(r.y*r.z - r.x*r.w)
        M[1, 3] = t.y
        M[2, 0] = 2*(r.x*r.z - r.y*r.w)
        M[2, 1] = 2*(r.y*r.z + r.x*r.w)
        M[2, 2] = 1 - 2*(r.x*r.x + r.y*r.y)
        M[2, 3] = t.z

        p_out = M @ pos

        q_in = np.array([quat[0], quat[1], quat[2], quat[3]])
        q_tf = np.array([r.x, r.y, r.z, r.w])
        q_out = _quat_multiply(q_tf, q_in)

        return p_out[:3], q_out


def _quat_multiply(q1, q2):
    x1, y1, z1, w1 = q1
    x2, y2, z2, w2 = q2
    return np.array([
        w1*x2 + x1*w2 + y1*z2 - z1*y2,
        w1*y2 - x1*z2 + y1*w2 + z1*x2,
        w1*z2 + x1*y2 - y1*x2 + z1*w2,
        w1*w2 - x1*x2 - y1*y2 - z1*z2,
    ])


def main(args=None):
    rclpy.init(args=args)
    node = KalmanPredictorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
