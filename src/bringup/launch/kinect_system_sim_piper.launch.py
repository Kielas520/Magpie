"""Kinect + VLM 仿真验证系统。

启动后：
  1. Kinect 相机驱动（话题 remap 到 /camera/color/*, /camera/depth/*）
  2. 标定可视化（base_link → camera_base TF + 视锥 Marker）
  3. object_pose_node（从标定 JSON 发布静态 TF）
  4. Piper 机械臂模型 + RViz

用法:
  source /home/tsingtech/piper_ros/install/setup.bash
  source /home/tsingtech/Azure_Kinect_ROS_Driver/install/setup.bash
  source install/setup.bash
  ros2 launch object_pose_pkg kinect_system.launch.py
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

    # ── 1. Kinect 驱动 ──────────────────────────────────────────────
    # 话题 remap: Kinect 原生话题 → 系统期望的 /camera/color/* 等
    kinect_node = Node(
        package='azure_kinect_ros_driver',
        executable='node',
        output='screen',
        parameters=[{
            'depth_enabled': True,
            # 'depth_mode': 'WFOV_UNBINNED',
            'depth_unit': '32FC1',           # meters, 无需单位转换
            'color_enabled': True,
            'color_format': 'bgra',
            'color_resolution': '1080P',
            'fps': 30,
            'point_cloud': False,
            'rgb_point_cloud': False,
        }],
        remappings=[
            ('rgb/image_raw',   '/camera/color/image_raw'),
            ('rgb/camera_info', '/camera/color/camera_info'),
            # depth_to_rgb = 深度图 warp 到 color 坐标系(1920x1080)
            ('depth_to_rgb/image_raw', '/camera/depth/image_raw'),
            ('depth_to_rgb/camera_info', '/camera/depth/camera_info'),
        ],
    )

    # ── 2. 标定可视化 ───────────────────────────────────────────────
    # camera_frame 设为 camera_base，兼容 Kinect 内部 TF 树：
    #   base_link → camera_base → depth_camera_link → rgb_camera_link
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

    # ── 3. object_pose_node ─────────────────────────────────────────
    object_pose = Node(
        package='object_pose_pkg',
        executable='object_pose_node',
        name='object_pose_node',
        output='screen',
        parameters=[{
            'calibration_json': LaunchConfiguration('calibration_json'),
            'base_frame': 'base_link',
            'camera_frame': 'camera_base',   # 标定 TF 的 child frame
        }],
    )

    # ── 4. VLM 引擎 ─────────────────────────────────────────────────
    vlm_node = Node(
        package='vlm_engine_pkg',
        executable='vlm_engine',
        name='vlm_robot_node',
        output='screen',
    )

    # ── 5. Tracking (CSRT, CPU) ───────────────────────────────────────
    # 把 VLM 的 bbox 转成连续跟踪，object_pose_node 才能拿到 3D 坐标
    tracking_node = Node(
        package='tracking_pkg',
        executable='local_tracking_node',
        name='local_tracking_node',
        output='screen',
        parameters=[{
            'camera_topic': '/camera/color/image_raw',
        }],
    )

    # ── 6. 卡尔曼预测器 ──────────────────────────────────────────────
    kalman_node = Node(
        package='kalman_predictor',
        executable='kalman_predictor_node',
        name='kalman_predictor_node',
        output='screen',
    )

    return LaunchDescription([
        calib_arg,
        kinect_node,
        visualizer,
        object_pose,
        vlm_node,
        tracking_node,
        kalman_node,
    ])
