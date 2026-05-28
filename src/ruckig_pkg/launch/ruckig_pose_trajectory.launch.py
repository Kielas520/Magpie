#!/usr/bin/env python3
"""
Launch file: Start Ruckig trajectory interpolation node
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """Generate launch description"""
    
    # 注意：参数值现在直接在 Node 的 parameters 中设置
    # 如果需要通过命令行覆盖，可以添加 DeclareLaunchArgument 并使用 LaunchConfiguration
    # 当前设计：参数值统一在 launch 文件中管理，节点代码中只提供默认值作为后备
    
    # Ruckig Cartesian trajectory node
    # 通过 parameters 传递参数值（会覆盖节点代码中的默认值）
    ruckig_node = Node(
        package='ruckig_pkg',
        executable='ruckig_pose_trajectory_node',
        name='RTJ_node',
        output='screen',
        parameters=[{
            'dof': 6,  # 固定为6DOF
            'max_velocity': [5.0, 5.0, 5.0, 5.0, 5.0, 5.0],  # [vx, vy, vz, vrx, vry, vrz]
            'max_acceleration': [3.0, 3.0, 3.0, 3.0, 3.0, 3.0],  # [ax, ay, az, arx, ary, arz]
            'max_jerk': [6.0, 6.0, 6.0, 6.0, 6.0, 6.0],  # [jx, jy, jz, jrx, jry, jrz]
            'control_cycle': 0.001,  # 控制周期，10ms (100Hz)
            'max_output_queue_size': 5000,  # 输出队列最大长度
            'use_axis_angle': False,  # 使用欧拉角表示
            'base_frame': 'base_link',  # 基础坐标系名称
            'ee_frame': 'tool0',  # 末端执行器坐标系名称（用于从 TF 读取初始位姿）
            'servo_frame_id': 'base_link',  # Servo 控制命令的 frame_id（UR5 使用 base_link，Panda 使用 panda_link0）
            'use_tf_for_initial_pose': True,  # 是否从 TF 读取初始位姿（True：从TF读取，False：使用硬编码值）
            'tf_timeout': 5.0,  # TF 查询超时时间（秒）
            'enable_position_feedback': False,  # 是否启用位置反馈（定期从TF读取真实位姿校正累积误差）
            'position_feedback_rate': 10.0,  # 位置反馈频率（Hz），默认10Hz
            'velocity_scale_factor': 2.5,  # 速度缩放因子，用于放大/缩小Ruckig输出的速度
        }]
    )
    
    
    return LaunchDescription([
        ruckig_node,
        # Uncomment to start test publisher node simultaneously
        # test_publisher_node,
    ])

