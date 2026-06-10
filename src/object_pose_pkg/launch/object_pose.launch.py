import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("object_pose_pkg")
    default_yaml = os.path.join(pkg_share, "config", "object_pose.yaml")
    calib_json = os.path.join(
        get_package_share_directory('object_pose_pkg'),
        'json/2026-06-09_22-18-43_calibration_cambase.json'
    )
    params_file_arg = DeclareLaunchArgument(
        "params_file",
        default_value=default_yaml,
        description="Full path to the ROS 2 parameters file for object_pose nodes",
    )

    calibration_visualizer = Node(
        package="object_pose_pkg",
        executable="calibration_visualizer",
        name="calibration_visualizer",
        output="screen",
        parameters=[
                os.path.join(
                    get_package_share_directory('object_pose_pkg'),
                    'config', 'object_pose.yaml',
                ),
                {'calibration_json': calib_json, 'camera_frame': 'camera_base'},
            ],
    )

    object_pose_node = Node(
        package="object_pose_pkg",
        executable="object_pose_node",
        name="object_pose_node",
        output="screen",
        parameters=[
                os.path.join(
                    get_package_share_directory('object_pose_pkg'),
                    'config', 'object_pose.yaml',
                ),
                {'calibration_json': calib_json, 'camera_frame': 'camera_base'},
            ],
    )

    object_pose_marker_node = Node(
        package="object_pose_pkg",
        executable="object_pose_marker_node",
        name="object_pose_marker_node",
        output="screen",
        parameters=[
                os.path.join(
                    get_package_share_directory('object_pose_pkg'),
                    'config', 'object_pose.yaml',
                ),
                {'calibration_json': calib_json, 'camera_frame': 'camera_base'},
            ],
    )

    return LaunchDescription([
        params_file_arg,
        calibration_visualizer,
        object_pose_node,
        object_pose_marker_node,
    ])
