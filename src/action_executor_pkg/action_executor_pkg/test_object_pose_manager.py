"""
测试ObjectPoseManager的简单脚本

使用方法：
1. 确保object_pose_node正在运行
2. 运行此脚本：ros2 run action_executor_pkg test_object_pose_manager
"""

import rclpy
from rclpy.node import Node
from .object_pose_manager import ObjectPoseManager
import time


class TestNode(Node):
    """测试节点"""
    
    def __init__(self):
        super().__init__('test_object_pose_manager')
        
        # 创建ObjectPoseManager
        self.pose_manager = ObjectPoseManager(self, pose_timeout_sec=2.0)
        
        # 创建定时器，定期查询位姿
        self.timer = self.create_timer(1.0, self.timer_callback)
        
        self.get_logger().info("Test node started. Waiting for pose data...")
        self.get_logger().info("Make sure object_pose_node is running!")
    
    def timer_callback(self):
        """定时器回调，查询并打印所有物体的位姿"""
        all_objects = self.pose_manager.get_all_objects()
        
        if not all_objects:
            self.get_logger().info("No objects in cache. Waiting...")
            return
        
        self.get_logger().info(f"Found {len(all_objects)} object(s): {all_objects}")
        
        for obj_name in all_objects:
            pose_stamped = self.pose_manager.get_pose(obj_name)
            if pose_stamped:
                pos = pose_stamped.pose.position
                self.get_logger().info(
                    f"  {obj_name}: "
                    f"({pos.x:.3f}, {pos.y:.3f}, {pos.z:.3f}), "
                    f"frame_id: {pose_stamped.header.frame_id}"
                )
            else:
                self.get_logger().warn(f"  {obj_name}: pose expired or not found")


def main(args=None):
    rclpy.init(args=args)
    node = TestNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
