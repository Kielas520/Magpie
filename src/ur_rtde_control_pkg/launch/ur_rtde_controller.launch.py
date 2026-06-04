import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("ur_rtde_control_pkg")
    default_yaml = os.path.join(pkg_share, "config", "ur_rtde_controller.yaml")

    params_file_arg = DeclareLaunchArgument(
        "params_file",
        default_value=default_yaml,
        description="Full path to the ROS 2 parameters file for ur_rtde_controller_node",
    )

    node = Node(
        package="ur_rtde_control_pkg",
        executable="ur_rtde_controller_node",
        name="ur_rtde_controller_node",
        output="screen",
        parameters=[LaunchConfiguration("params_file")],
    )

    return LaunchDescription([params_file_arg, node])
