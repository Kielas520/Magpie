"""Launch calibration check: RViz + Piper model + calibration visualizer."""

import os

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    # ── 标定 JSON 路径 ──────────────────────────────────────────────
    default_calib = os.path.join(
        get_package_share_path('object_pose_pkg'),
        'json/2026-05-07_16-07-04_calibration.json',
    )
    # 用绝对路径，因为 json 放在 src 而非 install
    fallback_calib = os.path.join(
        os.path.dirname(__file__), '../json/2026-05-07_16-07-04_calibration.json'
    )

    calib_arg = DeclareLaunchArgument(
        'calibration_json',
        default_value=fallback_calib,
        description='Path to hand-eye calibration JSON',
    )

    # ── Piper robot model ───────────────────────────────────────────
    piper_desc_path = get_package_share_path('piper_description')
    urdf_path = piper_desc_path / 'urdf/piper_description.xacro'
    rviz_config = piper_desc_path / 'rviz/piper_ctrl.rviz'

    robot_state_pub = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{
            'robot_description': ParameterValue(
                Command(['xacro ', str(urdf_path)]), value_type=str
            ),
        }],
    )

    joint_state_pub = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        parameters=[{'rate': 200.0}],
    )

    # ── RViz2 ────────────────────────────────────────────────────────
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', str(rviz_config)],
    )

    # ── Calibration visualizer ──────────────────────────────────────
    visualizer = Node(
        package='object_pose_pkg',
        executable='calibration_visualizer',
        name='calibration_visualizer',
        output='screen',
        parameters=[{
            'calibration_json': LaunchConfiguration('calibration_json'),
        }],
    )

    # ── object_pose_node (test mode, no tracker needed) ─────────────
    object_pose = Node(
        package='object_pose_pkg',
        executable='object_pose_node',
        name='object_pose_node',
        output='screen',
        parameters=[{
            'calibration_json': LaunchConfiguration('calibration_json'),
        }],
        # Start paused — wait for manual /object_pose/target injection
        # or VLM pipeline to start
    )

    # ── 卡尔曼预测器 ─────────────────────────────────────────────────
    kalman_node = Node(
        package='kalman_predictor',
        executable='kalman_predictor_node',
        name='kalman_predictor_node',
        output='screen',
    )

    return LaunchDescription([
        calib_arg,
        robot_state_pub,
        joint_state_pub,
        rviz_node,
        visualizer,
        kalman_node,
        # object_pose,   # uncomment when VLM/tracker pipeline is ready
    ])
