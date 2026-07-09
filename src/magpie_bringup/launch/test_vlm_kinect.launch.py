"""测试 launch: K4A pyk4a bridge + VLM。
用法: ros2 launch magpie_bringup test_vlm_kinect.launch.py color_resolution:=720P fps:=15
"""
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('color_resolution', default_value='720P'),
        DeclareLaunchArgument('fps', default_value='15'),

        ExecuteProcess(
            cmd=['/usr/bin/python3',
                 os.path.join(os.path.expanduser('~'),
                              'pyk4a_ros2_bridge', 'pyk4a_ros2_bridge', 'bridge.py'),
                 '--ros-args',
                 '-p', f"color_resolution:={LaunchConfiguration('color_resolution')}",
                 '-p', f"fps:={LaunchConfiguration('fps')}",
                 ],
            output='screen',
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
