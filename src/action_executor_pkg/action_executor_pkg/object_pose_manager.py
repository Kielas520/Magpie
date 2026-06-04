"""
ObjectPoseManager: 管理物体位姿缓存，提供查询接口

职责：
- 订阅 /object_pose/target topic
- 维护物体名称到3D位姿的映射
- 提供查询接口，根据物体名称获取最新位姿
- 处理位姿更新和超时
"""

import time
from rclpy.node import Node
from rclpy.duration import Duration
from magpie_interfaces.msg import ObjectPoseArray
from geometry_msgs.msg import PoseStamped


class ArmMotionCommander:
    """占位类，实际实现应提供移动控制接口"""
    def move_to_pose(self, target_pose: PoseStamped,time_out: float) -> bool:
        """移动到指定位姿，返回是否成功"""
        # 实际实现应包含运动规划和执行逻辑
        return True  # 占位返回成功
    

class GripperController:
    """占位类，实际实现应提供夹爪控制接口"""
    def open(self):
        """打开夹爪"""
        pass  # 占位实现
    
    def close(self):
        """关闭夹爪"""
        pass  # 占位实现


class ObjectPoseManager:
    """管理物体位姿缓存，提供查询接口"""
    
    def __init__(self, node: Node, pose_timeout_sec: float = 2.0,
                 topic_name: str = '/object_pose/target',
                 fallback_topic: str = ''):
        """
        初始化ObjectPoseManager

        Args:
            node: ROS 2节点实例
            pose_timeout_sec: 位姿超时时间（秒），超过此时间的位姿将被视为过期
            topic_name: 订阅的位姿话题名称
            fallback_topic: 回退话题（当主话题无数据时使用，空串则不订阅）
        """
        self.node = node
        self.pose_timeout = Duration(seconds=pose_timeout_sec)

        self.pose_cache = {}

        self.pose_sub = node.create_subscription(
            ObjectPoseArray,
            topic_name,
            self._pose_callback,
            10
        )
        node.get_logger().info(
            f"ObjectPoseManager initialized (topic: {topic_name}, timeout: {pose_timeout_sec}s)"
        )

        if fallback_topic and fallback_topic != topic_name:
            self._fallback_sub = node.create_subscription(
                ObjectPoseArray,
                fallback_topic,
                self._pose_callback,
                10
            )
            node.get_logger().info(
                f"ObjectPoseManager fallback topic: {fallback_topic}"
            )
        else:
            self._fallback_sub = None
    
    def _pose_callback(self, msg: ObjectPoseArray):
        """
        位姿topic回调函数，更新位姿缓存
        
        Args:
            msg: ObjectPoseArray消息
        """
        recv_time = self.node.get_clock().now()
        frame_id = msg.header.frame_id
        source_stamp = msg.header.stamp
        
        for obj_pose in msg.objects:
            object_name = obj_pose.item
            pose = obj_pose.pose
            
            # 更新缓存
            self.pose_cache[object_name] = (pose, frame_id, source_stamp, recv_time)
            
            self.node.get_logger().debug(
                f"Updated pose for '{object_name}': "
                f"({pose.position.x:.3f}, {pose.position.y:.3f}, {pose.position.z:.3f}), "
                f"frame_id: {frame_id}"
            )
    
    def get_pose(self, object_name: str) -> PoseStamped | None:
        """
        查询物体位姿
        
        Args:
            object_name: 物体名称（如 "red_cup"）
        
        Returns:
            PoseStamped: 如果位姿存在且未过期，返回PoseStamped；否则返回None
        """
        if object_name not in self.pose_cache:
            return None
        
        pose, frame_id, source_stamp, recv_time = self.pose_cache[object_name]
        now = self.node.get_clock().now()
        age = now - recv_time
        
        # 检查位姿是否过期
        if age > self.pose_timeout:
            # 删除过期位姿
            del self.pose_cache[object_name]
            return None
        
        # 转换为PoseStamped
        pose_stamped = PoseStamped()
        pose_stamped.header.stamp = source_stamp
        pose_stamped.header.frame_id = frame_id
        pose_stamped.pose = pose
        
        return pose_stamped
    
    def has_pose(self, object_name: str) -> bool:
        """
        检查物体位姿是否存在且未过期
        
        Args:
            object_name: 物体名称
        
        Returns:
            bool: 如果位姿存在且未过期返回True，否则返回False
        """
        return self.get_pose(object_name) is not None

    def wait_for_pose(
        self,
        object_name: str,
        timeout_sec: float = 2.0,
        poll_interval_sec: float = 0.05,
    ) -> PoseStamped | None:
        """
        等待物体位姿可用（存在且未过期），超时返回 None。

        Args:
            object_name: 物体名称
            timeout_sec: 最长等待时间（秒）
            poll_interval_sec: 轮询间隔（秒）
        """
        deadline = time.monotonic() + max(0.0, float(timeout_sec))
        sleep_sec = max(0.005, float(poll_interval_sec))

        while time.monotonic() < deadline:
            pose = self.get_pose(object_name)
            if pose is not None:
                return pose
            time.sleep(sleep_sec)
        pose = self.get_pose(object_name)
        if pose is None:
            self.node.get_logger().warn(
                f"Timeout waiting for pose of '{object_name}' "
                f"after {float(timeout_sec):.2f}s"
            )
        return pose
    
    def get_all_objects(self) -> list[str]:
        """
        获取缓存中所有物体名称列表
        
        Returns:
            list[str]: 物体名称列表
        """
        # 清理过期位姿
        now = self.node.get_clock().now()
        expired_objects = []
        
        for object_name, (_, _, _, recv_time) in self.pose_cache.items():
            age = now - recv_time
            if age > self.pose_timeout:
                expired_objects.append(object_name)
        
        for obj_name in expired_objects:
            del self.pose_cache[obj_name]
        
        return list(self.pose_cache.keys())
    
    def clear_cache(self):
        """清空位姿缓存"""
        self.pose_cache.clear()
        self.node.get_logger().info("Pose cache cleared")
