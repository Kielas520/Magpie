import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("global_executer_pkg")
    default_yaml = os.path.join(pkg_share, "config", "global_executer.yaml")

    params_file_arg = DeclareLaunchArgument(
        "params_file",
        default_value=default_yaml,
        description="Path to ROS 2 parameters file",
    )

    node = Node(
        package="global_executer_pkg",
        executable="global_executer_node",
        name="global_executer_node",
        output="screen",
        parameters=[LaunchConfiguration("params_file")],
    )

    return LaunchDescription([params_file_arg, node])
