#!/usr/bin/env python3
"""
calibration_visualizer: 在 RViz 中显示标定结果和 VLM 检测到的物体。

作用：
  1. 从标定 JSON 发布 base_link → camera_link 静态 TF
  2. 在相机位置画一个视锥标记（金色线框）
  3. 订阅 /object_pose/target，在物体位置画彩色球体
  4. 可选：订阅 /tracking/result 直接在图像上标注

启动方式：
  ros2 launch object_pose_pkg calibration_check.launch.py

依赖话题：
  - /object_pose/target  ← object_pose_node 发布
  - /tracking/result     ← tracking_pkg 发布（可选）
"""

import json
import os

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import TransformStamped
from visualization_msgs.msg import Marker, MarkerArray
from baige_interfaces.msg import ObjectPoseArray

from tf2_ros import StaticTransformBroadcaster


# ── 相机视锥参数（Orbbec Gemini 典型值） ──────────────────────────
CAM_FOV_H_DEG = 72.0       # 水平视场角（度）
CAM_FOV_V_DEG = 55.0       # 垂直视场角（度）
CAM_FRUSTUM_DEPTH = 0.3    # 视锥长度（米）

# 物体颜色调色板（按物体索引循环）
OBJECT_COLORS = [
    (1.0, 0.2, 0.2),  # 红
    (0.2, 1.0, 0.2),  # 绿
    (0.2, 0.5, 1.0),  # 蓝
    (1.0, 1.0, 0.2),  # 黄
    (1.0, 0.5, 0.0),  # 橙
    (0.8, 0.2, 0.8),  # 紫
]


class CalibrationVisualizer(Node):
    """在 RViz 中可视化标定结果和 VLM 检测到的物体。"""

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
        self._object_count = 0

        if calib_path and os.path.exists(calib_path):
            self._load_and_publish_calibration(calib_path)
        else:
            self.get_logger().warn(
                f'Calibration JSON not found: {calib_path}\n'
                'No base_link → camera_link TF will be published. '
                'The visualizer will still show /object_pose/target markers.'
            )

        # ── Marker 发布器 ───────────────────────────────────────────
        self._marker_pub = self.create_publisher(MarkerArray, '/calibration_markers', 10)

        # ── 订阅对象位姿 ────────────────────────────────────────────
        self.create_subscription(
            ObjectPoseArray, '/object_pose/target',
            self._object_pose_cb, 10,
        )

        # ── 定期重发相机视锥（静态 marker 有时会被 RViz 清除） ─────
        self.create_timer(2.0, self._publish_camera_frustum)

        self.get_logger().info('CalibrationVisualizer started')

    # ──────────────────────────────────────────────────────────────────
    #  标定加载
    # ──────────────────────────────────────────────────────────────────

    def _load_and_publish_calibration(self, json_path: str):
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

    # ──────────────────────────────────────────────────────────────────
    #  物体 Marker
    # ──────────────────────────────────────────────────────────────────

    def _object_pose_cb(self, msg: ObjectPoseArray):
        """收到 /object_pose/target → 在物体位置画球体。"""
        arr = MarkerArray()

        for i, obj in enumerate(msg.objects):
            color = OBJECT_COLORS[i % len(OBJECT_COLORS)]

            marker = Marker()
            marker.header.frame_id = obj.header.frame_id
            marker.header.stamp = obj.header.stamp
            marker.ns = 'detected_objects'
            marker.id = i
            marker.type = Marker.SPHERE
            marker.action = Marker.ADD
            marker.pose.position.x = obj.pose.position.x
            marker.pose.position.y = obj.pose.position.y
            marker.pose.position.z = obj.pose.position.z
            marker.pose.orientation.w = 1.0
            marker.scale.x = 0.06   # 直径 6cm
            marker.scale.y = 0.06
            marker.scale.z = 0.06
            marker.color.r = color[0]
            marker.color.g = color[1]
            marker.color.b = color[2]
            marker.color.a = 0.8
            marker.lifetime.sec = 1  # 定期刷新
            marker.frame_locked = False

            # 文字标签：物体名
            text = Marker()
            text.header.frame_id = obj.header.frame_id
            text.header.stamp = obj.header.stamp
            text.ns = 'object_labels'
            text.id = i
            text.type = Marker.TEXT_VIEW_FACING
            text.action = Marker.ADD
            text.pose.position.x = obj.pose.position.x
            text.pose.position.y = obj.pose.position.y
            text.pose.position.z = obj.pose.position.z + 0.08  # 球上方
            text.scale.z = 0.05  # 字体大小
            text.color.r = 1.0
            text.color.g = 1.0
            text.color.b = 1.0
            text.color.a = 1.0
            text.lifetime.sec = 1
            text.text = obj.item

            arr.markers.extend([marker, text])

        if arr.markers:
            self._marker_pub.publish(arr)
            self._object_count = len(msg.objects)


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
