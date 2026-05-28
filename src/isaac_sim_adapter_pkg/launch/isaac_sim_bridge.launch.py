#!/usr/bin/env python3
"""
Isaac Sim 桥接节点启动文件

功能：启动桥接节点，连接 ROS2 和 Isaac Sim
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
        default_value='[]',
        description='关节名称列表（JSON 格式，例如 ["shoulder_pan_joint", "shoulder_lift_joint", ...]）'
    )
    
    declare_control_mode = DeclareLaunchArgument(
        'control_mode',
        default_value='velocity',
        description='控制模式：position, velocity, 或 both'
    )
    
    declare_publish_rate = DeclareLaunchArgument(
        'publish_rate',
        default_value='100.0',
        description='命令发布频率（Hz）'
    )
    
    # 桥接节点
    bridge_node = Node(
        package='isaac_sim_adapter_pkg',
        executable='isaac_sim_bridge_node',
        name='isaac_sim_bridge_node',
        output='screen',
        parameters=[{
            'joint_names': LaunchConfiguration('joint_names'),
            'control_mode': LaunchConfiguration('control_mode'),
            'publish_rate': LaunchConfiguration('publish_rate'),
        }]
    )
    
    return LaunchDescription([
        declare_joint_names,
        declare_control_mode,
        declare_publish_rate,
        bridge_node,
    ])
