#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from rclpy.duration import Duration
from geometry_msgs.msg import PoseStamped, TwistStamped, Pose
from nav_msgs.msg import Path
from std_msgs.msg import Header
import numpy as np
from scipy.spatial.transform import Rotation
import tf2_ros
from tf2_ros import TransformException
import queue
from collections import deque
from threading import Lock

# 假设已正确安装该包
from ruckig_pkg.ruckig_planner import RuckigPlanner

class RuckigTrajectoryGenerationNode(Node):

    def __init__(self):
        super().__init__('RTJ_node')
        
        # 1. 初始化参数
        self._init_parameters()
        
        # 2. 初始化内部变量和队列
        self._init_variables()
        
        # 3. 初始化 TF 监听器
        self.tf_buffer = tf2_ros.Buffer(cache_time=Duration(seconds=10.0))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        
        # 4. 初始化通信接口 (Pub/Sub)
        self._init_communications()
        
        # 5. 启动状态机：使用定时器进行异步初始化，避免阻塞构造函数
        self.get_logger().info('节点已创建，等待 TF 数据以初始化位姿...')
        self.startup_timer = self.create_timer(1.0, self._startup_check_callback)
        
        # 主循环定时器占位符 (初始化完成后再创建)
        self.control_timer = None


    def _init_parameters(self):
        """参数声明与读取"""
        self.declare_parameter('control_cycle', 0.01)
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('ee_frame', 'tool0')
        self.declare_parameter('servo_frame_id', 'base_link')
        # 兼容旧参数：统一 6 维限制 [x, y, z, r, p, y]
        self.declare_parameter('max_velocity', [0.1] * 6)
        self.declare_parameter('max_acceleration', [0.08] * 6)
        self.declare_parameter('max_jerk', [0.02] * 6)
        # 新参数：xyz 与 rpy 分开设置（推荐）
        self.declare_parameter('max_velocity_xyz', [0.1, 0.1, 0.1])
        self.declare_parameter('max_velocity_rpy', [0.8, 0.8, 0.8])
        self.declare_parameter('max_acceleration_xyz', [0.08, 0.08, 0.08])
        self.declare_parameter('max_acceleration_rpy', [0.3, 0.3, 0.3])
        self.declare_parameter('max_jerk_xyz', [0.02, 0.02, 0.02])
        self.declare_parameter('max_jerk_rpy', [0.2, 0.2, 0.2])
        self.declare_parameter('use_split_limits', True)
        self.declare_parameter('use_axis_angle', False)
        self.declare_parameter('velocity_scale_factor', 1.0)  # 速度缩放倍数

        self.control_cycle = self.get_parameter('control_cycle').value
        self.base_frame = self.get_parameter('base_frame').value
        self.ee_frame = self.get_parameter('ee_frame').value
        self.servo_frame_id = self.get_parameter('servo_frame_id').value
        self.use_axis_angle = self.get_parameter('use_axis_angle').value
        self.velocity_scale_factor = self.get_parameter('velocity_scale_factor').value
        self.use_split_limits = self.get_parameter('use_split_limits').value
        
        if self.velocity_scale_factor != 1.0:
            self.get_logger().info(f'速度缩放因子已设置: {self.velocity_scale_factor:.4f}')
        
        self.dof = 6
        self.max_velocity = self._load_limit_vector('max_velocity')
        self.max_acceleration = self._load_limit_vector('max_acceleration')
        self.max_jerk = self._load_limit_vector('max_jerk')

    def _load_limit_vector(self, base_name: str) -> np.ndarray:
        """
        读取约束向量：
        - use_split_limits=True: 优先使用 {base_name}_xyz + {base_name}_rpy
        - use_split_limits=False: 使用旧参数 {base_name}
        """
        if self.use_split_limits:
            xyz = np.array(self.get_parameter(f'{base_name}_xyz').value, dtype=float)
            rpy = np.array(self.get_parameter(f'{base_name}_rpy').value, dtype=float)
            if xyz.size != 3 or rpy.size != 3:
                raise ValueError(
                    f'{base_name}_xyz 和 {base_name}_rpy 必须都是长度为3的数组'
                )
            merged = np.concatenate([xyz, rpy])
            self.get_logger().info(
                f'使用分组约束 {base_name}: xyz={xyz.tolist()} rpy={rpy.tolist()}'
            )
            return merged

        legacy = np.array(self.get_parameter(base_name).value[:self.dof], dtype=float)
        if legacy.size != self.dof:
            raise ValueError(f'{base_name} 必须是长度为{self.dof}的数组')
        self.get_logger().info(f'使用兼容约束 {base_name}: {legacy.tolist()}')
        return legacy

    def _init_variables(self):
        """内部变量初始化"""
        self.planner = None # 稍后初始化
        self.input_target_queue = queue.Queue()
        self.output_trajectory_queue = queue.Queue(maxsize=1000)
        
        # 路径可视化：使用 deque 自动管理长度
        self.path_history = deque(maxlen=2000)
        self.current_frame_id = self.base_frame # 初始默认值

    def _init_communications(self):
        """初始化发布者和订阅者"""
        qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=10)
        
        self.sub_target_pose = self.create_subscription(PoseStamped, 'target_ee_pose', self._target_pose_cb, qos)
        self.pub_servo_cmd = self.create_publisher(TwistStamped, '/servo_node/delta_twist_cmds', qos)
        self.pub_next_pose = self.create_publisher(PoseStamped, 'next_ee_pose', qos)
        self.pub_viz_path = self.create_publisher(Path, 'interpolated_ee_trajectory_path', qos)

    def _startup_check_callback(self):
        """
        启动检查回调：
        周期性检查 TF 是否就绪。一旦就绪，获取初始位姿，初始化 Planner，
        销毁本定时器，并启动主控制循环。
        """
        initial_pose = self._get_tf_pose()

        if initial_pose is not None:
            self.get_logger().info(f'成功获取初始位姿: {initial_pose[:3]}')

            # 1. 初始化 Ruckig 算法
            self.planner = RuckigPlanner(
                dof=self.dof,
                control_period=self.control_cycle,
                max_velocity=self.max_velocity,
                max_acceleration=self.max_acceleration,
                max_jerk=self.max_jerk
            )
            self.planner.set_initial_current(initial_pose)
            # 传入获取实际位姿的回调函数
            self.planner.start(self.input_target_queue, self.output_trajectory_queue, 
                             pose_callback=self._get_tf_pose)

            # 2. 销毁启动定时器 (任务完成)
            self.destroy_timer(self.startup_timer)

            # 3. 启动主控制循环（消费 Ruckig 输出并发布）
            self.control_timer = self.create_timer(self.control_cycle, self._control_loop_cb)

            self.get_logger().info('系统初始化完成，进入主控制循环。')
        else:
            self.get_logger().warn(f'等待初始 TF ({self.base_frame} -> {self.ee_frame})...', throttle_duration_sec=2.0)

    # ================= 核心逻辑回调 =================

    def _target_pose_cb(self, msg: PoseStamped):
        """接收新的目标位姿"""
        if self.planner is None:
            return
            
        target_6dof = self._pose_to_array(msg.pose)
        if target_6dof is None:
            return

        self.current_frame_id = msg.header.frame_id # 更新 Frame ID
        try:
            self.input_target_queue.put_nowait(target_6dof)
            self.get_logger().info('收到新目标点，已加入规划队列。')
        except queue.Full:
            self.get_logger().warn('输入队列已满，丢弃目标点。')

    def _control_loop_cb(self):
        """高频控制循环：从规划器输出队列取状态并发布 Pose/Twist"""
        try:
            state = self.output_trajectory_queue.get_nowait()
        except queue.Empty:
            return

        pos_array = state['position']
        vel_array = state['velocity']

        if not isinstance(vel_array, np.ndarray):
            vel_array = np.array(vel_array)

        # 1) 发布下一时刻位姿
        pose_msg = self._array_to_pose_stamped(pos_array, self.current_frame_id)
        self.pub_next_pose.publish(pose_msg)

        # 2) 发布速度指令（支持整体缩放）
        vel_array_scaled = vel_array * self.velocity_scale_factor
        twist_msg = self._array_to_twist_stamped(vel_array_scaled, self.servo_frame_id)
        self.pub_servo_cmd.publish(twist_msg)

        # 3) 发布轨迹可视化
        self._publish_path_viz(pose_msg)

    # ================= 工具函数 / Helpers =================

    def _get_tf_pose(self):
        """尝试从 TF 获取当前位姿，失败返回 None"""
        try:
            # Time(seconds=0) 获取最新
            t = self.tf_buffer.lookup_transform(
                self.base_frame, self.ee_frame, rclpy.time.Time()
            )
            
            pos = [t.transform.translation.x, t.transform.translation.y, t.transform.translation.z]
            quat = [t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w]
            
            euler = Rotation.from_quat(quat).as_euler('xyz', degrees=False)
            return np.concatenate([pos, euler])
        except TransformException:
            return None

    def _pose_to_array(self, pose: Pose):
        """Pose -> [x,y,z,rx,ry,rz]"""
        try:
            pos = [pose.position.x, pose.position.y, pose.position.z]
            quat = [pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w]
            euler = Rotation.from_quat(quat).as_euler('xyz', degrees=False)
            return np.concatenate([pos, euler])
        except ValueError as e:
            self.get_logger().error(f'四元数转换失败: {e}')
            return None

    def _array_to_pose_stamped(self, arr, frame_id):
        """[x,y,z,rx,ry,rz] -> PoseStamped"""
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = frame_id
        
        msg.pose.position.x = float(arr[0])
        msg.pose.position.y = float(arr[1])
        msg.pose.position.z = float(arr[2])
        
        if self.use_axis_angle:
            # 假设你有 axis_angle_to_quaternion 实现，或者这里简化处理
            # 建议统一使用 scipy
            r = Rotation.from_rotvec([arr[3], arr[4], arr[5]])
            q = r.as_quat()
        else:
            r = Rotation.from_euler('xyz', [arr[3], arr[4], arr[5]], degrees=False)
            q = r.as_quat()
            
        msg.pose.orientation.x = float(q[0])
        msg.pose.orientation.y = float(q[1])
        msg.pose.orientation.z = float(q[2])
        msg.pose.orientation.w = float(q[3])
        return msg

    def _array_to_twist_stamped(self, vel_arr, frame_id):
        """[vx,vy,vz,wx,wy,wz] -> TwistStamped"""
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = frame_id
        msg.twist.linear.x = float(vel_arr[0])
        msg.twist.linear.y = float(vel_arr[1])
        msg.twist.linear.z = float(vel_arr[2])
        msg.twist.angular.x = float(vel_arr[3])
        msg.twist.angular.y = float(vel_arr[4])
        msg.twist.angular.z = float(vel_arr[5])
        return msg

    def _publish_path_viz(self, new_pose_stamped):
        """发布可视化路径"""
        self.path_history.append(new_pose_stamped)
        
        path_msg = Path()
        path_msg.header = new_pose_stamped.header
        path_msg.poses = list(self.path_history)
        
        self.pub_viz_path.publish(path_msg)

    def destroy_node(self):
        if self.planner:
            self.planner.end()
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = RuckigTrajectoryGenerationNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()