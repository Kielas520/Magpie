"""测试 launch: K4A C++ bridge + VLM。
用法: ros2 launch magpie_bringup test_vlm_kinect.launch.py color_resolution:=720P fps:=15
"""
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    k4a_config = os.path.join(
        get_package_share_directory('k4a_ros2_bridge'),
        'config', 'k4a_bridge.yaml',
    )

    return LaunchDescription([
        DeclareLaunchArgument('color_resolution', default_value='720P'),
        DeclareLaunchArgument('fps', default_value='15'),

        Node(
            package='k4a_ros2_bridge',
            executable='k4a_bridge_node',
            name='k4a_bridge',
            output='screen',
            parameters=[
                k4a_config,
                {
                    'color_resolution': LaunchConfiguration('color_resolution'),
                    'fps': LaunchConfiguration('fps'),
                },
            ],
        ),

        Node(
            package='vlm_engine_pkg',
            executable='vlm_engine',
            name='vlm_robot_node',
            output='screen',
            parameters=[os.path.join(
                get_package_share_directory('vlm_engine_pkg'),
                'config', 'vlm_engine.yaml',
            )],
        ),
    ])
