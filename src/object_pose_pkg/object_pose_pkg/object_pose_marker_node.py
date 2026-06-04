#!/usr/bin/env python3
"""物体位姿 RViz Marker 可视化节点。

订阅 /object_pose/predicted (或 /object_pose/target)，发布 MarkerArray 到 RViz。
"""

import rclpy
from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray
from magpie_interfaces.msg import ObjectPoseArray
from geometry_msgs.msg import Pose


class ObjectPoseMarkerNode(Node):

    def __init__(self):
        super().__init__('object_pose_marker_node')

        self.declare_parameter('topic', '/object_pose/predicted')
        self.declare_parameter('fallback_topic', '/object_pose/target')
        self.declare_parameter('marker_scale', 0.04)
        self.declare_parameter('marker_lifetime_sec', 0.5)

        topic = self.get_parameter('topic').value
        fallback = self.get_parameter('fallback_topic').value
        self._scale = self.get_parameter('marker_scale').value
        self._lifetime = self.get_parameter('marker_lifetime_sec').value

        self._pub = self.create_publisher(MarkerArray, '/object_pose_markers', 10)

        # 优先订阅预测位姿，不存在则用原始位姿
        self.create_subscription(ObjectPoseArray, topic, self._cb, 10)
        self.get_logger().info(f'订阅 {topic}')
        if fallback and fallback != topic:
            self.create_subscription(ObjectPoseArray, fallback, self._cb, 10)
            self.get_logger().info(f'也订阅 {fallback}')

        self.get_logger().info('物体位姿 Marker 节点已启动')

    @staticmethod
    def _color_for_name(name: str):
        """根据物体名生成颜色。"""
        h = hash(name)
        colors = [
            (1.0, 0.3, 0.3),  # 红
            (0.3, 1.0, 0.3),  # 绿
            (0.3, 0.3, 1.0),  # 蓝
            (1.0, 1.0, 0.3),  # 黄
            (1.0, 0.3, 1.0),  # 紫
            (0.3, 1.0, 1.0),  # 青
            (1.0, 0.6, 0.2),  # 橙
        ]
        return colors[abs(h) % len(colors)]

    def _cb(self, msg: ObjectPoseArray):
        now = self.get_clock().now().to_msg()
        markers = MarkerArray()
        n = len(msg.objects)
        if n == 0:
            return

        for i, obj in enumerate(msg.objects):
            frame = obj.header.frame_id or 'base_link'

            # 球体 marker
            sphere = Marker()
            sphere.header.frame_id = frame
            sphere.header.stamp = now
            sphere.ns = 'objects'
            sphere.id = i
            sphere.type = Marker.SPHERE
            sphere.action = Marker.ADD
            sphere.scale.x = self._scale * 2
            sphere.scale.y = self._scale * 2
            sphere.scale.z = self._scale * 2
            sphere.color.r, sphere.color.g, sphere.color.b = self._color_for_name(obj.item)
            sphere.color.a = 0.8
            sphere.lifetime.sec = int(self._lifetime)
            sphere.lifetime.nanosec = int((self._lifetime % 1) * 1e9)

            # 让物体贴地: z 取一半 scale（球心在物体位姿下方）
            sphere.pose.position.x = float(obj.pose.position.x)
            sphere.pose.position.y = float(obj.pose.position.y)
            sphere.pose.position.z = float(obj.pose.position.z) - self._scale
            sphere.pose.orientation.w = 1.0

            markers.markers.append(sphere)

            # 文字 label
            label = Marker()
            label.header.frame_id = frame
            label.header.stamp = now
            label.ns = 'labels'
            label.id = i + n  # offset to avoid collision
            label.type = Marker.TEXT_VIEW_FACING
            label.action = Marker.ADD
            label.scale.z = self._scale * 2.5
            label.color.r, label.color.g, label.color.b = (1.0, 1.0, 1.0)
            label.color.a = 1.0
            label.lifetime.sec = int(self._lifetime)
            label.lifetime.nanosec = int((self._lifetime % 1) * 1e9)
            label.text = obj.item
            label.pose.position.x = float(obj.pose.position.x)
            label.pose.position.y = float(obj.pose.position.y)
            label.pose.position.z = float(obj.pose.position.z) + self._scale * 2
            label.pose.orientation.w = 1.0

            markers.markers.append(label)

        self._pub.publish(markers)

        # 打印状态（仅在有物体时）
        names = [o.item for o in msg.objects]
        self.get_logger().info(f'显示 {n} 个物体: {names}', throttle_duration_sec=1.0)


def main(args=None):
    rclpy.init(args=args)
    node = ObjectPoseMarkerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
