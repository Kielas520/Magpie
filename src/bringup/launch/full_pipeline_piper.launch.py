"""全流程 launch：Kinect + VLM + Tracking + 位姿 + 动作执行 + 仿真验证。

启动全部节点后执行:
  python3 scripts/terminal_vlm.py "找到盒子的位置"

数据流:
  VLM bbox → tracking (CSRT) → object_pose (3D) → action_executor → /execute_pose action

仿真验证（无真机）：
  display_xacro.launch.py + piper_control_node (auto_enable=false) 可在 RViz 看到轨迹

用法:
  source /home/tsingtech/piper_ros/install/setup.bash
  source /home/tsingtech/Azure_Kinect_ROS_Driver/install/setup.bash
  source install/setup.bash
  ros2 launch object_pose_pkg full_pipeline.launch.py
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    calib_json = os.path.join(
        os.path.dirname(__file__), '../json/2026-05-07_16-07-04_calibration_cambase.json'
    )

    return LaunchDescription([

        # ── 1. Kinect ────────────────────────────────────────────────
        Node(
            package='azure_kinect_ros_driver',
            executable='node',
            output='screen',
            parameters=[{
                'depth_enabled': True, 'depth_unit': '32FC1', 'color_enabled': True,
                'color_format': 'bgra', 'color_resolution': '1080P',
                'fps': 30, 'point_cloud': False, 'rgb_point_cloud': False,
            }],
            remappings=[
                ('rgb/image_raw',   '/camera/color/image_raw'),
                ('rgb/camera_info', '/camera/color/camera_info'),
                # depth_to_rgb = 深度图 warp 到 color 坐标系(1920x1080),
                # 这样 tracking 的 bbox (color 系) 和 depth 像素对齐
                ('depth_to_rgb/image_raw', '/camera/depth/image_raw'),
                ('depth_to_rgb/camera_info', '/camera/depth/camera_info'),
            ],
        ),

        # ── 2. 标定可视化 ────────────────────────────────────────────
        Node(
            package='object_pose_pkg',
            executable='calibration_visualizer',
            name='calibration_visualizer',
            output='screen',
            parameters=[{
                'calibration_json': calib_json,
                'camera_frame': 'camera_base',
            }],
        ),

        # ── 3. VLM 引擎 ──────────────────────────────────────────────
        Node(
            package='vlm_engine_pkg',
            executable='vlm_engine',
            name='vlm_robot_node',
            output='screen',
        ),

        # ── 4. Tracking (CSRT) ───────────────────────────────────────
        Node(
            package='tracking_pkg',
            executable='local_tracking_node',
            name='local_tracking_node',
            output='screen',
        ),

        # ── 5. 物体位姿 ──────────────────────────────────────────────
        Node(
            package='object_pose_pkg',
            executable='object_pose_node',
            name='object_pose_node',
            output='screen',
            parameters=[{
                'calibration_json': calib_json,
                'camera_frame': 'camera_base',
            }],
        ),

        # ── 6. 卡尔曼预测器 ──────────────────────────────────────────
        Node(
            package='kalman_predictor',
            executable='kalman_predictor_node',
            name='kalman_predictor_node',
            output='screen',
        ),

        # ── 7. 动作执行器 ────────────────────────────────────────────
        # ee_down_orientation 已改为 Piper 的末端朝下姿态
        Node(
            package='action_executor_pkg',
            executable='action_executor_node',
            name='action_executor_node',
            output='screen',
            parameters=[{
                'ee_down_orientation_x': 0.000,
                'ee_down_orientation_y': 0.999,
                'ee_down_orientation_z': -0.008,
                'ee_down_orientation_w': 0.053,
            }],
        ),

        # ── 8. Piper 真机控制 ─────────────────────────────────────────
        # 安全第一步: auto_enable=true, move_speed_rate=10 (慢速)
        # 手放在急停上再测试！
        Node(
            package='piper_control_pkg',
            executable='piper_control_node',
            name='piper_control_node',
            output='screen',
            parameters=[{
                'can_port': 'can0',
                'auto_enable': True,
                'move_speed_rate': 20,
                'gripper_open_pos': 0.07,
                'gripper_close_pos': 0.01,
            }],
        ),
    ])
