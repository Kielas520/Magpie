import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("voice_command_pkg")
    default_yaml = os.path.join(pkg_share, "config", "voice_command.yaml")

    params_file_arg = DeclareLaunchArgument(
        "params_file",
        default_value=default_yaml,
        description="Full path to the ROS 2 parameters file for voice_command_node",
    )

    node = Node(
        package="voice_command_pkg",
        executable="voice_command_node",
        name="voice_command_node",
        output="screen",
        parameters=[LaunchConfiguration("params_file")],
    )

    return LaunchDescription([params_file_arg, node])
