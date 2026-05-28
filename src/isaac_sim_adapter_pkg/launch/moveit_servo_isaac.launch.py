#!/usr/bin/env python3
"""
MoveIt Servo 到 Isaac Sim 集成启动文件

功能：
- 启动 moveit_servo 到 Isaac Sim 的桥接节点
- 配置参数
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """生成 launch 描述"""
    
    # 声明 launch 参数
    declare_joint_names = DeclareLaunchArgument(
        'joint_names',
        default_value='["shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint", "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"]',
        description='关节名称列表（JSON 格式）'
    )
    
    declare_controller_topic = DeclareLaunchArgument(
        'controller_command_topic',
        default_value='/joint_trajectory_controller/joint_trajectory',
        description='ros2_control 控制器的话题名称（moveit_servo 输出）'
    )
    
    declare_control_mode = DeclareLaunchArgument(
        'control_mode',
        default_value='position',
        description='控制模式：position, velocity, 或 both'
    )
    
    declare_publish_rate = DeclareLaunchArgument(
        'publish_rate',
        default_value='100.0',
        description='命令发布频率（Hz）'
    )
    
    declare_use_interpolation = DeclareLaunchArgument(
        'use_trajectory_interpolation',
        default_value='true',
        description='是否对轨迹点进行插值'
    )
    
    # 桥接节点
    bridge_node = Node(
        package='isaac_sim_adapter_pkg',
        executable='moveit_servo_to_isaac_bridge',
        name='moveit_servo_to_isaac_bridge',
        output='screen',
        parameters=[{
            'joint_names': LaunchConfiguration('joint_names'),
            'controller_command_topic': LaunchConfiguration('controller_command_topic'),
            'control_mode': LaunchConfiguration('control_mode'),
            'publish_rate': LaunchConfiguration('publish_rate'),
            'use_trajectory_interpolation': LaunchConfiguration('use_trajectory_interpolation'),
        }]
    )
    
    return LaunchDescription([
        declare_joint_names,
        declare_controller_topic,
        declare_control_mode,
        declare_publish_rate,
        declare_use_interpolation,
        bridge_node,
    ])
