#!/usr/bin/env python3
"""
末端执行器速度发布节点
订阅真实UR机械臂的信息，计算并发布末端速度
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from rclpy.duration import Duration
from geometry_msgs.msg import TwistStamped
from std_msgs.msg import Header
import tf2_ros
from tf2_ros import TransformException
from scipy.spatial.transform import Rotation
import numpy as np


class EEVelocityPublisher(Node):
    """末端执行器速度发布节点"""
    
    def __init__(self):
        super().__init__('ee_velocity_publisher')
        
        # 参数声明
        self.declare_parameter('base_frame', 'base')  # 默认使用 'base' 而不是 'base_link'
        self.declare_parameter('ee_frame', 'tool0')
        self.declare_parameter('publish_rate', 125.0)  # 125Hz
        
        self.base_frame = self.get_parameter('base_frame').value
        self.ee_frame = self.get_parameter('ee_frame').value
        self.publish_rate = self.get_parameter('publish_rate').value
        
        # 初始化TF监听器
        self.tf_buffer = tf2_ros.Buffer(cache_time=Duration(seconds=1.0))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        
        # 初始化发布者
        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )
        self.velocity_publisher = self.create_publisher(
            TwistStamped,
            '/ee_velocity_topic',
            qos
        )
        
        # 存储上一时刻的位姿和时间
        self.last_position = None
        self.last_orientation = None
        self.last_time = None
        
        # 标志：是否已经成功获取过TF数据（用于控制日志输出）
        self.tf_available = False
        
        # 创建定时器，以125Hz频率发布
        timer_period = 1.0 / self.publish_rate
        self.timer = self.create_timer(timer_period, self.publish_velocity)
        
        self.get_logger().info(
            f'末端速度发布节点已启动\n'
            f'  - 基坐标系: {self.base_frame}\n'
            f'  - 末端坐标系: {self.ee_frame}\n'
            f'  - 发布频率: {self.publish_rate} Hz\n'
            f'  - 发布话题: /ee_velocity_topic'
        )
    
    def get_current_pose(self):
        """
        从TF获取当前末端执行器位姿
        返回: (position, orientation, timestamp) 或 None
        """
        try:
            # 获取最新变换
            transform = self.tf_buffer.lookup_transform(
                self.base_frame,
                self.ee_frame,
                rclpy.time.Time()
            )
            
            # 提取位置
            position = np.array([
                transform.transform.translation.x,
                transform.transform.translation.y,
                transform.transform.translation.z
            ])
            
            # 提取四元数
            quaternion = np.array([
                transform.transform.rotation.x,
                transform.transform.rotation.y,
                transform.transform.rotation.z,
                transform.transform.rotation.w
            ])
            
            # 获取时间戳
            timestamp = transform.header.stamp
            
            # 标记TF数据已可用
            if not self.tf_available:
                self.tf_available = True
                self.get_logger().info(
                    f'成功获取TF变换 ({self.base_frame} -> {self.ee_frame})，开始发布速度数据'
                )
            
            return position, quaternion, timestamp
            
        except TransformException as e:
            # 只在第一次失败时输出警告，之后静默等待
            if not self.tf_available:
                self.get_logger().warn(
                    f'等待TF变换 ({self.base_frame} -> {self.ee_frame})...',
                    throttle_duration_sec=2.0
                )
            return None
    
    def quaternion_to_rotation_matrix(self, quaternion):
        """
        将四元数转换为旋转矩阵
        输入: [x, y, z, w]
        """
        r = Rotation.from_quat(quaternion)
        return r.as_matrix()
    
    def compute_angular_velocity(self, q1, q2, dt):
        """
        从两个四元数计算角速度
        使用四元数差分方法
        """
        if dt <= 0:
            return np.zeros(3)
        
        # 计算相对旋转
        r1 = Rotation.from_quat(q1)
        r2 = Rotation.from_quat(q2)
        r_rel = r2 * r1.inv()
        
        # 转换为旋转向量（轴角表示）
        rotvec = r_rel.as_rotvec()
        
        # 角速度 = 旋转向量 / 时间
        angular_velocity = rotvec / dt
        
        return angular_velocity
    
    def publish_velocity(self):
        """定时器回调：计算并发布末端速度"""
        # 获取当前位姿
        pose_data = self.get_current_pose()
        
        if pose_data is None:
            return
        
        current_position, current_orientation, current_time = pose_data
        
        # 转换为时间对象
        current_time_obj = rclpy.time.Time(
            seconds=current_time.sec,
            nanoseconds=current_time.nanosec
        )
        
        # 如果是第一次，只存储数据，不发布
        if self.last_position is None:
            self.last_position = current_position.copy()
            self.last_orientation = current_orientation.copy()
            self.last_time = current_time_obj
            return
        
        # 计算时间差
        dt = (current_time_obj - self.last_time).nanoseconds / 1e9
        
        # 如果时间差太小或太大，跳过
        if dt <= 0 or dt > 0.1:  # 最大允许100ms
            self.last_position = current_position.copy()
            self.last_orientation = current_orientation.copy()
            self.last_time = current_time_obj
            return
        
        # 计算线速度（修正符号：取负号以匹配实际速度方向）
        linear_velocity = -(current_position - self.last_position) / dt
        
        # 计算角速度（修正符号：取负号以匹配实际角速度方向）
        angular_velocity = -self.compute_angular_velocity(
            self.last_orientation,
            current_orientation,
            dt
        )
        
        # 创建TwistStamped消息
        twist_msg = TwistStamped()
        twist_msg.header.stamp = current_time
        twist_msg.header.frame_id = self.base_frame
        
        # 填充线速度
        twist_msg.twist.linear.x = float(linear_velocity[0])
        twist_msg.twist.linear.y = float(linear_velocity[1])
        twist_msg.twist.linear.z = float(linear_velocity[2])
        
        # 填充角速度
        twist_msg.twist.angular.x = float(angular_velocity[0])
        twist_msg.twist.angular.y = float(angular_velocity[1])
        twist_msg.twist.angular.z = float(angular_velocity[2])
        
        # 发布消息
        self.velocity_publisher.publish(twist_msg)
        
        # 更新存储的数据
        self.last_position = current_position.copy()
        self.last_orientation = current_orientation.copy()
        self.last_time = current_time_obj


def main(args=None):
    rclpy.init(args=args)
    
    node = EEVelocityPublisher()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

