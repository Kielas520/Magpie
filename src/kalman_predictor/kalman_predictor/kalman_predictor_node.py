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
        self.declare_parameter("r_fp_rot", 1e-2)
        self.declare_parameter("r_fp_xyz", 1e-2)

        self.declare_parameter("q_rot", 1e-2)
        self.declare_parameter("q_vel_rot", 0.1)

        self.declare_parameter("r_cutie_xy", 3e-3)
        self.declare_parameter("r_cutie_z", 3e-2)
        self.declare_parameter("q_offset", 1e-6)

        self.declare_parameter("min_updates", 10)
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
        self._r_fp_rot = self.get_parameter("r_fp_rot").value
        self._r_fp_xyz = self.get_parameter("r_fp_xyz").value
        self._q_rot = self.get_parameter("q_rot").value
        self._q_vel_rot = self.get_parameter("q_vel_rot").value
        self._r_cutie_xy = self.get_parameter("r_cutie_xy").value
        self._r_cutie_z = self.get_parameter("r_cutie_z").value
        self._q_offset = self.get_parameter("q_offset").value
        self._max_jump = self.get_parameter("max_jump_dist").value
        self._min_updates = self.get_parameter("min_updates").value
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
        self._stop_resume_timeout = 0.0
        self._pred_log_cnt = 0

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

        self._last_tf = None
        try:
            from tf2_ros import Buffer, TransformListener
            self._tf_buffer = Buffer()
            self._tf_listener = TransformListener(self._tf_buffer, self)
        except ImportError:
            self._tf_buffer = None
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
        self._dims_cache.clear()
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
                             meas_noise_xyz=self._r_fp_xyz,
                             meas_noise_rot=self._r_fp_rot)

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

            pred = z_pos - (kf.X[np.array([0, 2, 4])] + kf.X[np.array([12, 13, 14])])
            dist = np.linalg.norm(pred)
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

        camera_tf = self._lookup_tf()
        ok = camera_tf is not None
        arr.header.frame_id = self._base_frame if ok else self._camera_frame

        marker_arr = MarkerArray()
        to_remove = []

        for name, kf in list(self._trackers.items()):
            time_since_obs = now - self._last_obs_time.get(name, now)
            if time_since_obs > self._lost_timeout:
                to_remove.append(name)
                continue

            # DETECTING 阶段: 速度状态未收敛，暂不发布预测
            if not kf.is_ready():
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

            if ok:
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

            bid = abs(hash(name)) % 1000000

            box = Marker()
            box.header = arr.header
            box.ns = "kalman_bbox"
            box.id = bid
            box.type = Marker.CUBE
            box.action = Marker.ADD
            box.pose = obj_pose.pose
            if name in self._dims_cache:
                dims = self._dims_cache[name]
                box.scale.x = float(dims[0])
                box.scale.y = float(dims[1])
                box.scale.z = float(dims[2])
            else:
                box.scale.x = box.scale.y = box.scale.z = 0.05
            box.color.r = 0.0; box.color.g = 1.0; box.color.b = 0.0
            box.color.a = 0.5
            box.lifetime.sec = int(self._lost_timeout) + 1
            marker_arr.markers.append(box)

            for axis, ax_color, q_rot in [
                (0, (1.0, 0.0, 0.0), np.array([0.0, 0.0, 0.0, 1.0])),
                (1, (0.0, 1.0, 0.0), np.array([0.0, 0.0, 0.70710678, 0.70710678])),
                (2, (0.0, 0.0, 1.0), np.array([0.0, -0.70710678, 0.0, 0.70710678])),
            ]:
                arrow = Marker()
                arrow.header = arr.header
                arrow.ns = f"kalman_axis_{axis}"
                arrow.id = bid + 100000 * (axis + 1)
                arrow.type = Marker.ARROW
                arrow.action = Marker.ADD
                arrow.pose.position = obj_pose.pose.position
                q_axis = _quat_multiply(
                    np.array([obj_pose.pose.orientation.x, obj_pose.pose.orientation.y,
                              obj_pose.pose.orientation.z, obj_pose.pose.orientation.w]),
                    q_rot)
                arrow.pose.orientation.x = float(q_axis[0])
                arrow.pose.orientation.y = float(q_axis[1])
                arrow.pose.orientation.z = float(q_axis[2])
                arrow.pose.orientation.w = float(q_axis[3])
                arrow.scale.x = 0.08
                arrow.scale.y = 0.01
                arrow.scale.z = 0.02
                arrow.color.r = ax_color[0]
                arrow.color.g = ax_color[1]
                arrow.color.b = ax_color[2]
                arrow.color.a = 0.9
                arrow.lifetime.sec = int(self._lost_timeout) + 1
                marker_arr.markers.append(arrow)

            box = None
            arrow = None

        for name in to_remove:
            bid = abs(hash(name)) % 1000000
            for ns, mid in [
                ("kalman_bbox", bid),
                ("kalman_axis_0", bid + 100000),
                ("kalman_axis_1", bid + 200000),
                ("kalman_axis_2", bid + 300000),
            ]:
                dm = Marker()
                dm.header = arr.header
                dm.ns = ns
                dm.id = mid
                dm.action = Marker.DELETE
                marker_arr.markers.append(dm)
            self._trackers.pop(name, None)
            self._last_predict_time.pop(name, None)
            self._last_obs_time.pop(name, None)
            self._dims_cache.pop(name, None)

        if arr.objects:
            self._pub.publish(arr)
            self._pred_log_cnt += 1
            if self._pred_log_cnt % 100 == 1:
                obj0 = arr.objects[0]
                self.get_logger().info(
                    f'[predicted] frame_id={arr.header.frame_id} '
                    f'{obj0.item}=({obj0.pose.position.x:.4f},{obj0.pose.position.y:.4f},{obj0.pose.position.z:.4f})')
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
        self._trackers[name] = Kalman6D(init_pos=z_pos, init_quat=z_quat,
                                        min_updates=self._min_updates)
        self._innovation_big_count[name] = 0

    def _lookup_tf(self):
        if self._tf_buffer is None:
            return None
        try:
            t = self._tf_buffer.lookup_transform(
                self._base_frame, self._camera_frame,
                rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=1.0))
            self._last_tf = t.transform
            return t.transform
        except Exception:
            return self._last_tf

    @staticmethod
    def _transform(camera_tf, pos, quat):
        t = camera_tf.translation
        r = camera_tf.rotation
        pos = np.array([pos[0], pos[1], pos[2], 1.0], dtype=np.float64)
        M = np.eye(4, dtype=np.float64)
        M[0, 0] = 1.0 - 2.0*(r.y*r.y + r.z*r.z)
        M[0, 1] = 2.0*(r.x*r.y - r.z*r.w)
        M[0, 2] = 2.0*(r.x*r.z + r.y*r.w)
        M[0, 3] = t.x
        M[1, 0] = 2.0*(r.x*r.y + r.z*r.w)
        M[1, 1] = 1.0 - 2.0*(r.x*r.x + r.z*r.z)
        M[1, 2] = 2.0*(r.y*r.z - r.x*r.w)
        M[1, 3] = t.y
        M[2, 0] = 2.0*(r.x*r.z - r.y*r.w)
        M[2, 1] = 2.0*(r.y*r.z + r.x*r.w)
        M[2, 2] = 1.0 - 2.0*(r.x*r.x + r.y*r.y)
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
if __name__ == "__main__":
    main()
