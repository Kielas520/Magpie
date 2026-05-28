#!/usr/bin/env python3
"""
测试发布节点：用于向Ruckig节点发送当前位姿和目标位姿（PoseStamped格式）
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, Pose, Point, Quaternion
from std_msgs.msg import Header
import time
import math


class TestPublisher(Node):
    """测试发布节点"""
    
    def __init__(self):
        super().__init__('test_publisher')
        
        # 发布者：发送当前末端执行器位姿
        self.current_pose_publisher = self.create_publisher(
            PoseStamped,
            'curr_ee_pose',
            10
        )
        
        # 发布者：发送目标末端执行器位姿
        self.target_pose_publisher = self.create_publisher(
            PoseStamped,
            'target_ee_pose',
            10
        )
        
        # 定时器：定期发送测试数据
        self.timer = self.create_timer(5.0, self.publish_test_data)
        
        self.counter = 0
        self.initial_pose_sent = False
        self.get_logger().info('测试发布节点已启动')
        self.get_logger().info('将每5秒发送一次目标位姿')
    
    def euler_to_quaternion(self, roll, pitch, yaw):
        """
        将欧拉角（ZYX顺序）转换为四元数
        输入: (roll, pitch, yaw) 单位：弧度
        返回: (qx, qy, qz, qw)
        """
        cy = math.cos(yaw * 0.5)
        sy = math.sin(yaw * 0.5)
        cp = math.cos(pitch * 0.5)
        sp = math.sin(pitch * 0.5)
        cr = math.cos(roll * 0.5)
        sr = math.sin(roll * 0.5)
        
        qw = cr * cp * cy + sr * sp * sy
        qx = sr * cp * cy - cr * sp * sy
        qy = cr * sp * cy + sr * cp * sy
        qz = cr * cp * sy - sr * sp * cy
        
        return (qx, qy, qz, qw)
    
    def create_pose_stamped(self, x, y, z, roll, pitch, yaw, frame_id='base_link'):
        """
        创建PoseStamped消息
        输入: 位置 (x, y, z) 和 欧拉角 (roll, pitch, yaw)
        """
        pose_stamped = PoseStamped()
        pose_stamped.header = Header()
        pose_stamped.header.stamp = self.get_clock().now().to_msg()
        pose_stamped.header.frame_id = frame_id
        
        # 位置
        pose_stamped.pose.position.x = float(x)
        pose_stamped.pose.position.y = float(y)
        pose_stamped.pose.position.z = float(z)
        
        # 姿态：欧拉角转四元数
        qx, qy, qz, qw = self.euler_to_quaternion(roll, pitch, yaw)
        pose_stamped.pose.orientation.x = float(qx)
        pose_stamped.pose.orientation.y = float(qy)
        pose_stamped.pose.orientation.z = float(qz)
        pose_stamped.pose.orientation.w = float(qw)
        
        return pose_stamped
    
    def publish_test_data(self):
        """发布测试数据"""
        # 首先发送初始位姿（仅第一次）
        if not self.initial_pose_sent:
            initial_pose = self.create_pose_stamped(
                x=0.0,
                y=0.0,
                z=0.5,
                roll=0.0,
                pitch=0.0,
                yaw=0.0
            )
            self.current_pose_publisher.publish(initial_pose)
            self.get_logger().info('已发送初始位姿: x=0.0, y=0.0, z=0.5, roll=0.0, pitch=0.0, yaw=0.0')
            self.initial_pose_sent = True
            time.sleep(0.5)  # 等待一下再发送目标
        
        self.counter += 1
        
        # 生成随机目标位姿
        import random
        
        # 随机位置（在合理范围内）
        target_x = random.uniform(-0.3, 0.3)
        target_y = random.uniform(-0.3, 0.3)
        target_z = random.uniform(0.3, 0.7)
        
        # 随机姿态（欧拉角）
        target_roll = random.uniform(-math.pi/4, math.pi/4)
        target_pitch = random.uniform(-math.pi/4, math.pi/4)
        target_yaw = random.uniform(-math.pi/2, math.pi/2)
        
        # 创建目标位姿
        target_pose = self.create_pose_stamped(
            x=target_x,
            y=target_y,
            z=target_z,
            roll=target_roll,
            pitch=target_pitch,
            yaw=target_yaw
        )
        
        self.target_pose_publisher.publish(target_pose)
        self.get_logger().info(
            f'发布测试数据 #{self.counter} - '
            f'目标位置: ({target_x:.3f}, {target_y:.3f}, {target_z:.3f}), '
            f'目标姿态: (roll={target_roll:.3f}, pitch={target_pitch:.3f}, yaw={target_yaw:.3f})'
        )


def main(args=None):
    rclpy.init(args=args)
    
    node = TestPublisher()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
