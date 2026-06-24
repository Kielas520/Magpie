#!/usr/bin/env python3
"""
calibration_visualizer: 在 RViz 中显示标定结果。

作用：
  1. 从标定 JSON 发布 base_link → camera_link 静态 TF
  2. 在相机位置画一个视锥标记（金色线框）

启动方式：
  ros2 launch object_pose_pkg calibration_check.launch.py
"""

import json
import os

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import TransformStamped
from visualization_msgs.msg import Marker, MarkerArray

from tf2_ros import StaticTransformBroadcaster


# ── 相机视锥参数（Orbbec Gemini 典型值） ──────────────────────────
CAM_FOV_H_DEG = 72.0       # 水平视场角（度）
CAM_FOV_V_DEG = 55.0       # 垂直视场角（度）
CAM_FRUSTUM_DEPTH = 0.3    # 视锥长度（米）


class CalibrationVisualizer(Node):
    """在 RViz 中可视化标定结果（静态 TF + 相机视锥）。"""

    def __init__(self):
        super().__init__('calibration_visualizer')

        # ── 参数 ────────────────────────────────────────────────────
        self.declare_parameter('calibration_json', '')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('camera_frame', 'camera_link')

        calib_path = self.get_parameter('calibration_json').value
        self._base_frame   = self.get_parameter('base_frame').value
        self._camera_frame = self.get_parameter('camera_frame').value

        # ── 发布校准静态 TF ─────────────────────────────────────────
        self._static_broadcaster = StaticTransformBroadcaster(self)

        if calib_path and os.path.exists(calib_path):
            self._load_and_publish_calibration(calib_path)
        else:
            self.get_logger().warning(
                f'Calibration JSON not found: {calib_path}\n'
                'No base_link → camera_link TF will be published.'
            )

        # ── Marker 发布器 ───────────────────────────────────────────
        self._marker_pub = self.create_publisher(MarkerArray, '/calibration_markers', 10)

        # ── 定期重发相机视锥（静态 marker 有时会被 RViz 清除） ─────
        self.create_timer(2.0, self._publish_camera_frustum)

        self.get_logger().info('CalibrationVisualizer started')

    # ──────────────────────────────────────────────────────────────────
    #  标定加载
    # ──────────────────────────────────────────────────────────────────

    def _load_and_publish_calibration(self, json_path: str):
        try:
            with open(json_path) as f:
                calib = json.load(f)
            t = TransformStamped()
            t.header.stamp = self.get_clock().now().to_msg()
            t.header.frame_id = self._base_frame
            t.child_frame_id  = self._camera_frame
            t.transform.translation.x = calib['position'][0]
            t.transform.translation.y = calib['position'][1]
            t.transform.translation.z = calib['position'][2]
            t.transform.rotation.x = calib['orientation'][0]
            t.transform.rotation.y = calib['orientation'][1]
            t.transform.rotation.z = calib['orientation'][2]
            t.transform.rotation.w = calib['orientation'][3]

            self._static_broadcaster.sendTransform(t)

            self.get_logger().info(
                f'Loaded calibration from {json_path}\n'
                f'  Published static TF: {self._base_frame} → {self._camera_frame}\n'
                f'  Position: {calib["position"]}\n'
                f'  Orientation: {calib["orientation"]}'
            )
        except Exception as e:
            self.get_logger().error(f"Failed to load calibration JSON '{json_path}': {e}")

    # ──────────────────────────────────────────────────────────────────
    #  相机视锥 Marker
    # ──────────────────────────────────────────────────────────────────

    def _publish_camera_frustum(self):
        """在 camera_link 处画一个视锥，表示相机视野。"""
        h_rad = CAM_FOV_H_DEG * 3.14159 / 180.0
        v_rad = CAM_FOV_V_DEG * 3.14159 / 180.0
        d = CAM_FRUSTUM_DEPTH
        h2 = d * (h_rad / 2.0)  # half-width at depth d
        v2 = d * (v_rad / 2.0)  # half-height at depth d

        # 视锥顶点（相机光心）：(0,0,0) in camera_link
        # 远端四个顶点：(+h2, +v2, d), (-h2, +v2, d), (-h2, -v2, d), (+h2, -v2, d)
        # 相机坐标系: X=右, Y=下, Z=前
        pts = [
            (0.0, 0.0, 0.0), ( h2,  v2, d),   # 0→1
            (0.0, 0.0, 0.0), (-h2,  v2, d),   # 0→2
            (0.0, 0.0, 0.0), (-h2, -v2, d),   # 0→3
            (0.0, 0.0, 0.0), ( h2, -v2, d),   # 0→4
            ( h2,  v2, d),   (-h2,  v2, d),   # 1→2
            (-h2,  v2, d),   (-h2, -v2, d),   # 2→3
            (-h2, -v2, d),   ( h2, -v2, d),   # 3→4
            ( h2, -v2, d),   ( h2,  v2, d),   # 4→1
        ]

        marker = Marker()
        marker.header.frame_id = self._camera_frame
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = 'camera_frustum'
        marker.id = 0
        marker.type = Marker.LINE_LIST
        marker.action = Marker.ADD
        marker.scale.x = 0.005  # 线宽
        marker.color.r = 1.0
        marker.color.g = 0.85
        marker.color.b = 0.0
        marker.color.a = 0.8
        marker.lifetime.sec = 3
        marker.frame_locked = True

        for px, py, pz in pts:
            from geometry_msgs.msg import Point
            marker.points.append(Point(x=px, y=py, z=pz))

        arr = MarkerArray()
        arr.markers.append(marker)
        self._marker_pub.publish(arr)

def main(args=None):
    rclpy.init(args=args)
    node = CalibrationVisualizer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
