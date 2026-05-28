#!/usr/bin/env python3
"""
Launch file: 初始化UR机械臂到固定初始位姿
使用MoveIt2将真实UR机械臂移动到E1.md中定义的初始位姿

使用方法:
    ros2 launch ruckig_pkg ur_init_pose.launch.py
    
参数:
    - target_pose.position.x/y/z: 目标位置 (默认: -0.224, 0.652, 0.657)
    - target_pose.orientation.x/y/z/w: 目标姿态四元数 (默认: 0.992, -0.100, -0.076, -0.031)
    - planning_group: 规划组名称 (默认: manipulator)
    - wait_for_execution: 是否等待执行完成 (默认: true)
    - max_planning_attempts: 最大规划尝试次数 (默认: 5)
    - planning_time: 规划时间限制 (默认: 10.0秒)
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """生成launch描述"""
    
    # 声明launch参数
    declare_target_x = DeclareLaunchArgument(
        'target_pose.position.x',
        default_value='-0.224',
        description='目标位置 X 坐标'
    )
    
    declare_target_y = DeclareLaunchArgument(
        'target_pose.position.y',
        default_value='0.652',
        description='目标位置 Y 坐标'
    )
    
    declare_target_z = DeclareLaunchArgument(
        'target_pose.position.z',
        default_value='0.657',
        description='目标位置 Z 坐标'
    )
    
    declare_orientation_x = DeclareLaunchArgument(
        'target_pose.orientation.x',
        default_value='0.992',
        description='目标姿态四元数 X'
    )
    
    declare_orientation_y = DeclareLaunchArgument(
        'target_pose.orientation.y',
        default_value='-0.100',
        description='目标姿态四元数 Y'
    )
    
    declare_orientation_z = DeclareLaunchArgument(
        'target_pose.orientation.z',
        default_value='-0.076',
        description='目标姿态四元数 Z'
    )
    
    declare_orientation_w = DeclareLaunchArgument(
        'target_pose.orientation.w',
        default_value='-0.031',
        description='目标姿态四元数 W'
    )
    
    declare_planning_group = DeclareLaunchArgument(
        'planning_group',
        default_value='manipulator',
        description='MoveIt规划组名称'
    )
    
    declare_wait_for_execution = DeclareLaunchArgument(
        'wait_for_execution',
        default_value='true',
        description='是否等待执行完成'
    )
    
    declare_max_attempts = DeclareLaunchArgument(
        'max_planning_attempts',
        default_value='5',
        description='最大规划尝试次数'
    )
    
    declare_planning_time = DeclareLaunchArgument(
        'planning_time',
        default_value='10.0',
        description='规划时间限制（秒）'
    )
    
    # UR初始位姿节点
    # ROS2会自动将字符串参数转换为相应的类型（float, int, bool等）
    ur_init_pose_node = Node(
        package='ruckig_pkg',
        executable='ur_init_pose_node',
        name='ur_init_pose_node',
        output='screen',
        parameters=[{
            'target_pose.position.x': LaunchConfiguration('target_pose.position.x'),
            'target_pose.position.y': LaunchConfiguration('target_pose.position.y'),
            'target_pose.position.z': LaunchConfiguration('target_pose.position.z'),
            'target_pose.orientation.x': LaunchConfiguration('target_pose.orientation.x'),
            'target_pose.orientation.y': LaunchConfiguration('target_pose.orientation.y'),
            'target_pose.orientation.z': LaunchConfiguration('target_pose.orientation.z'),
            'target_pose.orientation.w': LaunchConfiguration('target_pose.orientation.w'),
            'planning_group': LaunchConfiguration('planning_group'),
            'wait_for_execution': LaunchConfiguration('wait_for_execution'),
            'max_planning_attempts': LaunchConfiguration('max_planning_attempts'),
            'planning_time': LaunchConfiguration('planning_time'),
        }]
    )
    
    return LaunchDescription([
        declare_target_x,
        declare_target_y,
        declare_target_z,
        declare_orientation_x,
        declare_orientation_y,
        declare_orientation_z,
        declare_orientation_w,
        declare_planning_group,
        declare_wait_for_execution,
        declare_max_attempts,
        declare_planning_time,
        ur_init_pose_node,
    ])
