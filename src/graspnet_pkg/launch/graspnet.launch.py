import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("graspnet_pkg")
    default_yaml = os.path.join(pkg_share, "config", "graspnet.yaml")
    default_checkpoint = os.path.join(pkg_share, "checkpoint-kn.tar")

    params_file_arg = DeclareLaunchArgument(
        "params_file",
        default_value=default_yaml,
        description="Full path to the ROS 2 parameters file for graspnet nodes",
    )

    checkpoint_arg = DeclareLaunchArgument(
        "checkpoint_path",
        default_value=default_checkpoint,
        description="Path to GraspNet model checkpoint (checkpoint-kn.tar or checkpoint-rs.tar)",
    )

    graspnet_node = Node(
        package="graspnet_pkg",
        executable="graspnet_node",
        name="graspnet_node",
        output="screen",
        parameters=[
            LaunchConfiguration("params_file"),
            {"checkpoint_path": LaunchConfiguration("checkpoint_path")},
        ],
    )

    return LaunchDescription([
        params_file_arg,
        checkpoint_arg,
        graspnet_node,
    ])
