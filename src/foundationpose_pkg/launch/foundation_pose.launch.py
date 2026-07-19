"""FoundationPose 6D 全链路 launch: Coordinator + Cutie + Kalman + Planner。

替换旧版 tracking_pkg (OSTrack) + object_pose_pkg (深度投影)。

用法:
  ros2 launch foundationpose_pkg foundation_pose.launch.py \
    robot_ip:=192.168.10.174 gripper_port:=/dev/ttyUSB0

远程服务配置:
  fp_address:=tcp://127.0.0.1:5555    (本地 FP)
  samhq_url:=http://192.168.10.242:9003
  hunyuan3d_url:=http://192.168.10.242:18081
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    calib_json = os.path.join(
        get_package_share_directory("object_pose_pkg"),
        "json", "2026-07-05_20-26-24_calibration.json",
    )

    return LaunchDescription([
        SetEnvironmentVariable("PYTORCH_CUDA_ALLOC_CONF", "expandable_segments:True"),
        DeclareLaunchArgument("robot_ip", default_value="192.168.10.174",
                              description="UR5 控制柜 IP"),
        DeclareLaunchArgument("gripper_port", default_value="/dev/ttyUSB0",
                              description="夹爪串口"),
        DeclareLaunchArgument("speed", default_value="0.50",
                              description="moveL 线速度 (m/s)"),
        DeclareLaunchArgument("acceleration", default_value="1.2",
                              description="moveL 加速度 (m/s²)"),
        DeclareLaunchArgument("fp_address", default_value="tcp://127.0.0.1:5555",
                              description="FoundationPose ZMQ 地址"),
        DeclareLaunchArgument("samhq_url", default_value="http://192.168.10.242:9003",
                              description="SAM-HQ HTTP 地址"),
        DeclareLaunchArgument("hunyuan3d_url", default_value="http://192.168.10.242:18081",
                              description="Hunyuan3D HTTP 地址"),
        DeclareLaunchArgument("camera_frame", default_value="rgb_camera_link",
                              description="相机坐标系名称"),
        DeclareLaunchArgument("cutie_max_internal_size", default_value="480",
                               description="Cutie internal resize (reduces VRAM, -1 for native)"),
        DeclareLaunchArgument("cutie_fast", default_value="false",
                               description="Cutie fast mode: fewer mem frames, lower top_k"),
        DeclareLaunchArgument("debug_timing", default_value="true",
                              description="Log per-frame timing breakdown every 30 frames"),
        DeclareLaunchArgument("debug_display", default_value="true",
                              description="Publish debug mask and FP bbox overlay images"),

        # ── 0. Kinect ────────────────────────────────────────────────
        Node(
            package="azure_kinect_ros_driver", executable="node",
            output="screen",
            parameters=[{
                "depth_enabled": True, "depth_unit": "32FC1",
                "color_enabled": True, "color_format": "bgra",
                "color_resolution": "1080P", "fps": 30,
                "point_cloud": False, "rgb_point_cloud": False,
            }],
            remappings=[
                ("rgb/image_raw", "/camera/color/image_raw"),
                ("rgb/camera_info", "/camera/color/camera_info"),
                ("depth_to_rgb/image_raw", "/camera/depth/image_raw"),
                ("depth_to_rgb/camera_info", "/camera/depth/camera_info"),
            ],
        ),

        # ── 1. 标定可视化 ──────────────────────────────────────────
        Node(
            package="object_pose_pkg", executable="calibration_visualizer",
            name="calibration_visualizer", output="screen",
            parameters=[
                os.path.join(get_package_share_directory("object_pose_pkg"),
                             "config", "object_pose.yaml"),
                {"calibration_json": calib_json,
                 "camera_frame": LaunchConfiguration("camera_frame")},
            ],
        ),

        # ── 2. VLM ─────────────────────────────────────────────────
        Node(
            package="vlm_engine_pkg", executable="vlm_engine",
            name="vlm_robot_node", output="screen",
            parameters=[
                os.path.join(get_package_share_directory("vlm_engine_pkg"),
                             "config", "vlm_engine.yaml"),
            ],
        ),

        # ── 3. FoundationPose Coordinator ──────────────────────────
        Node(
            package="foundationpose_pkg",
            executable="foundation_pose_coordinator",
            name="foundation_pose_coordinator", output="screen",
            parameters=[
                {
                    "samhq_url": LaunchConfiguration("samhq_url"),
                    "fp_address": LaunchConfiguration("fp_address"),
                    "hunyuan3d_url": LaunchConfiguration("hunyuan3d_url"),
                    "camera_frame": LaunchConfiguration("camera_frame"),
                    "fp_interval": 0.2,
                    "fp_register_timeout_ms": 300000,
                    "hunyuan3d_timeout": 600.0,
                    "cutie_seg_threshold": 0.1,
                    "cutie_max_internal_size": ParameterValue(
                        LaunchConfiguration("cutie_max_internal_size"),
                        value_type=int),
                    "cutie_fast": ParameterValue(
                        LaunchConfiguration("cutie_fast"),
                        value_type=bool),
                    "debug_timing": ParameterValue(
                        LaunchConfiguration("debug_timing"),
                        value_type=bool),
                    "debug_display": ParameterValue(
                        LaunchConfiguration("debug_display"),
                        value_type=bool),
                    "depth_min_valid_pixels": 5,
                    "color_topic": "/camera/color/image_raw",
                    "depth_topic": "/camera/depth/image_raw",
                    "camera_info_topic": "/camera/color/camera_info",
                    "target_topic": "/object_pose/target",
                    "cutie_pose_topic": "/object_pose/cutie_pos",
                    "gravity_snap": True,
                    "gravity_frame": "base_link",
                    "gravity_direction": [0.0, 0.0, 1.0],
                    "gravity_snap_threshold_deg": 30.0,
                }
            ],
        ),

        # ── 4. Kalman ──────────────────────────────────────────────
        Node(
            package="kalman_predictor",
            executable="kalman_predictor_node",
            name="kalman_predictor_node", output="screen",
            parameters=[
                os.path.join(get_package_share_directory("kalman_predictor"),
                             "config", "kalman_predictor.yaml"),
                {
                    "target_topic": "/object_pose/target",
                    "cutie_pose_topic": "/object_pose/cutie_pos",
                    "camera_frame": LaunchConfiguration("camera_frame"),
                },
            ],
        ),

        # ── 5. Marker ─────────────────────────────────────────────
        Node(
            package="object_pose_pkg", executable="object_pose_marker_node",
            name="object_pose_marker_node", output="screen",
            parameters=[
                os.path.join(get_package_share_directory("object_pose_pkg"),
                             "config", "object_pose.yaml"),
            ],
        ),

        # ── 6. GlobalPlanner (6D) ─────────────────────────────────
        Node(
            package="global_planner_pkg",
            executable="global_planner_node",
            name="global_planner_node", output="screen",
            parameters=[
                os.path.join(get_package_share_directory("global_planner_pkg"),
                             "config", "global_planner.yaml"),
            ],
        ),

        # ── 7. UR5 RTDE ──────────────────────────────────────────
        Node(
            package="ur_rtde_control_pkg",
            executable="ur_rtde_controller_node",
            name="ur_rtde_controller_node", output="screen",
            parameters=[
                os.path.join(get_package_share_directory("ur_rtde_control_pkg"),
                             "config", "ur_rtde_controller.yaml"),
                {
                    "robot_ip": LaunchConfiguration("robot_ip"),
                    "speed": LaunchConfiguration("speed"),
                    "acceleration": LaunchConfiguration("acceleration"),
                },
            ],
        ),

        # ── 8. Gripper ────────────────────────────────────────────
        Node(
            package="gripper_pkg", executable="robotiq_2f140_node",
            name="robotiq_2f140_node", output="screen",
            parameters=[
                os.path.join(get_package_share_directory("gripper_pkg"),
                             "config", "robotiq_2f140.yaml"),
                {"serial_port": LaunchConfiguration("gripper_port")},
            ],
        ),

        # ── 9. Workspace ──────────────────────────────────────────
        Node(
            package="ur_rtde_control_pkg", executable="workspace_visualizer",
            name="workspace_visualizer", output="screen",
            parameters=[{
                "global_planner_yaml": os.path.join(
                    get_package_share_directory("global_planner_pkg"),
                    "config", "global_planner.yaml"),
            }],
        ),
    ])
