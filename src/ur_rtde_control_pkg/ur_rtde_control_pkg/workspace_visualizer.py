#!/usr/bin/env python3
"""
workspace_visualizer: 在 RViz 中可视化限位空间/工作空间。

该节点从 global_planner_pkg 的配置文件中读取 `workspace_corners` 参数，
并在 RViz 中绘制出三维工作空间的线框。
"""

import os
import yaml
import rclpy
from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Point
from ament_index_python.packages import get_package_share_directory


class WorkspaceVisualizer(Node):
    """在 RViz 中可视化机器人工作空间（8个角点组成的三维框）。"""

    def __init__(self):
        super().__init__('workspace_visualizer')

        # ── 参数声明 ──────────────────────────────────────────────────
        self.declare_parameter('workspace_corners', [0.0] * 24)
        self.declare_parameter('global_planner_yaml', '')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('publish_rate', 1.0)  # Hz

        self._base_frame = self.get_parameter('base_frame').value
        self._publish_rate = self.get_parameter('publish_rate').value

        # 获取并初始化 corners
        corners_flat = self.get_parameter('workspace_corners').value
        
        # 尝试从指定的 YAML 文件直接读取，以便不受 ROS 2 节点名匹配限制
        yaml_path = self.get_parameter('global_planner_yaml').value
        if not yaml_path:
            # 默认查找 global_planner_pkg 的 yaml
            try:
                gp_share = get_package_share_directory('global_planner_pkg')
                yaml_path = os.path.join(gp_share, 'config', 'global_planner.yaml')
            except Exception as e:
                self.get_logger().warning(f"无法获取 global_planner_pkg 的路径: {e}")

        if yaml_path and os.path.exists(yaml_path):
            try:
                with open(yaml_path, 'r') as f:
                    config = yaml.safe_load(f)
                
                # 支持带斜杠或不带斜杠的节点名形式
                gp_params = None
                if '/global_planner_node' in config:
                    gp_params = config['/global_planner_node'].get('ros__parameters', {})
                elif 'global_planner_node' in config:
                    gp_params = config['global_planner_node'].get('ros__parameters', {})
                
                if gp_params and 'workspace_corners' in gp_params:
                    corners_flat = gp_params['workspace_corners']
                    self.get_logger().info(f"成功从 {yaml_path} 加载工作空间角点数据")
            except Exception as e:
                self.get_logger().error(f"解析 {yaml_path} 失败: {e}")

        # 解析 8 个角点
        self._corners = self._reshape_corners(corners_flat)

        # ── Marker 发布器 ───────────────────────────────────────────
        self._marker_pub = self.create_publisher(MarkerArray, '/workspace_markers', 10)

        # 定时发布（保持在 RViz 中显示）
        self._timer = self.create_timer(1.0 / self._publish_rate, self._publish_workspace)
        self.get_logger().info('WorkspaceVisualizer node started.')

    def _reshape_corners(self, flat: list[float]) -> list[list[float]]:
        """将一维的 24 个浮点数重塑为 8x3 的三维坐标。"""
        corners = []
        for i in range(0, min(len(flat), 24), 3):
            corners.append([float(flat[i]), float(flat[i+1]), float(flat[i+2])])
        while len(corners) < 8:
            corners.append([0.0, 0.0, 0.0])
        return corners

    def _publish_workspace(self):
        """发布工作空间线框。"""
        # 检查是否为全零或未设置
        if all(all(abs(v) < 1e-6 for v in c) for c in self._corners):
            return

        now = self.get_clock().now().to_msg()
        markers = MarkerArray()

        # 1. 绘制 12 条边界线 (LINE_LIST)
        line_marker = Marker()
        line_marker.header.frame_id = self._base_frame
        line_marker.header.stamp = now
        line_marker.ns = 'workspace_bounds'
        line_marker.id = 0
        line_marker.type = Marker.LINE_LIST
        line_marker.action = Marker.ADD
        line_marker.scale.x = 0.006  # 线宽 6mm
        
        # 使用和标定可视化类似的明亮、对比度高的颜色（如金黄色、或亮青色）
        line_marker.color.r = 0.0
        line_marker.color.g = 1.0
        line_marker.color.b = 0.8
        line_marker.color.a = 0.8
        
        line_marker.lifetime.sec = 2
        line_marker.frame_locked = True

        # 8个顶点的连接关系 (0-3底面，4-7顶面，逆时针)
        # 底部：0-1-2-3-0
        # 顶部：4-5-6-7-4
        # 侧边：0-4, 1-5, 2-6, 3-7
        edges = [
            # 底部
            (0, 1), (1, 2), (2, 3), (3, 0),
            # 顶部
            (4, 5), (5, 6), (6, 7), (7, 4),
            # 侧部
            (0, 4), (1, 5), (2, 6), (3, 7)
        ]

        for start_idx, end_idx in edges:
            p_start = self._corners[start_idx]
            p_end = self._corners[end_idx]
            
            line_marker.points.append(Point(x=p_start[0], y=p_start[1], z=p_start[2]))
            line_marker.points.append(Point(x=p_end[0], y=p_end[1], z=p_end[2]))

        markers.markers.append(line_marker)

        # 2. 在工作空间中心显示一个文本标识
        cx = sum(c[0] for c in self._corners) / 8.0
        cy = sum(c[1] for c in self._corners) / 8.0
        
        # 取顶面的 Z 最大值作为文字悬浮位置
        z_max = max(c[2] for c in self._corners)

        text_marker = Marker()
        text_marker.header.frame_id = self._base_frame
        text_marker.header.stamp = now
        text_marker.ns = 'workspace_label'
        text_marker.id = 1
        text_marker.type = Marker.TEXT_VIEW_FACING
        text_marker.action = Marker.ADD
        text_marker.pose.position.x = cx
        text_marker.pose.position.y = cy
        text_marker.pose.position.z = z_max + 0.05  # 文字在工作空间顶部上方 5cm
        text_marker.pose.orientation.w = 1.0
        text_marker.scale.z = 0.04  # 字体高度 4cm
        text_marker.color.r = 1.0
        text_marker.color.g = 1.0
        text_marker.color.b = 1.0
        text_marker.color.a = 0.9
        text_marker.text = "WORKSPACE BOUNDS"
        text_marker.lifetime.sec = 2
        text_marker.frame_locked = True
        
        markers.markers.append(text_marker)

        self._marker_pub.publish(markers)


def main(args=None):
    rclpy.init(args=args)
    node = WorkspaceVisualizer()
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
