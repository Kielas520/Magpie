"""仿真启动：Piper 机械臂 RViz 可视化 + 标定 + sim_piper_node。

无需真机，在 RViz 中看到机械臂模型并接收 /execute_pose 动作。

用法:
  source /home/tsingtech/piper_ros/install/setup.bash
  source /home/tsingtech/Azure_Kinect_ROS_Driver/install/setup.bash
  source install/setup.bash
  ros2 launch bringup simulation.launch.py
"""

import os

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    # ── 标定 JSON ───────────────────────────────────────────────────
    calib_json = os.path.join(
        os.path.dirname(__file__), '../json/2026-05-07_16-07-04_calibration.json'
    )
    calib_arg = DeclareLaunchArgument(
        'calibration_json',
        default_value=calib_json,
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

    # ── RViz2 ───────────────────────────────────────────────────────
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', str(rviz_config)],
    )

    # ── 标定可视化 ──────────────────────────────────────────────────
    visualizer = Node(
        package='object_pose_pkg',
        executable='calibration_visualizer',
        name='calibration_visualizer',
        output='screen',
        parameters=[{
            'calibration_json': LaunchConfiguration('calibration_json'),
            'base_frame': 'base_link',
            'camera_frame': 'camera_base',
        }],
    )

    # ── sim_piper_node ──────────────────────────────────────────────
    sim_piper = Node(
        package='piper_control_pkg',
        executable='sim_piper_node',
        name='sim_piper_node',
        output='screen',
    )

    return LaunchDescription([
        calib_arg,
        robot_state_pub,
        rviz_node,
        visualizer,
        sim_piper,
    ])
