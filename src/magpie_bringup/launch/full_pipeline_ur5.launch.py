"""全流程 launch: FoundationPose 6D 架构 (v3)。

架构:
  FoundationPose Coordinator → /object_pose/target (FP 6D) + /object_pose/cutie_pos (Cutie 3D)
      → Kalman 15D 双源融合 → /object_pose/predicted
      → global_planner → /arm_cmd (Topic, ArmCmd)
      → ur_rtde_controller_node (servoL/moveL/servoJ)
      → TCP:30004 (RTDE 500Hz)

用法:
  ros2 launch magpie_bringup full_pipeline_ur5.launch.py \
    robot_ip:=192.168.10.174 \
    fp_address:=tcp://192.168.10.242:5555 \
    samhq_url:=http://192.168.10.242:9003 \
    hunyuan3d_url:=http://192.168.10.242:18081

SSH 隧道:
  ros2 launch magpie_bringup full_pipeline_ur5.launch.py \
    robot_ip:=192.168.10.174 \
    fp_address:=tcp://192.168.10.242:5555 \
    samhq_url:=http://127.0.0.1:9004 \
    hunyuan3d_url:=http://127.0.0.1:18081
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    calib_json = os.path.join(
        get_package_share_directory('object_pose_pkg'),
        'json/2026-07-05_20-26-24_calibration.json'
    )

    magpie_root = os.path.join(
        get_package_share_directory('magpie_bringup'), '..', '..', '..')

    k4a_config = os.path.join(
        get_package_share_directory('k4a_ros2_bridge'),
        'config', 'k4a_bridge.yaml',
    )

    return LaunchDescription([
        DeclareLaunchArgument('robot_ip', default_value='192.168.10.174',
                              description='UR5 control IP'),
        DeclareLaunchArgument('gripper_port', default_value='/dev/ttyUSB0',
                              description='Gripper serial port'),
        DeclareLaunchArgument('speed', default_value='0.50',
                              description='moveL speed (m/s)'),
        DeclareLaunchArgument('acceleration', default_value='1.2',
                              description='moveL acceleration (m/s²)'),
        DeclareLaunchArgument('timeout_sec', default_value='30.0',
                              description='moveTo timeout (s)'),
        DeclareLaunchArgument('camera_frame', default_value='rgb_camera_link',
                              description='Camera optical frame'),

        # ── 0. Kinect ──────────────────────────────────────────────────
        Node(
            package='k4a_ros2_bridge',
            executable='k4a_bridge_node',
            name='k4a_bridge',
            output='screen',
            parameters=[
                k4a_config,
                {
                    'color_resolution': '1080P',
                    'fps': 30,
                },
            ],
        ),

        # ── 1. Calibration visualizer ─────────────────────────────────
        Node(
            package='object_pose_pkg',
            executable='calibration_visualizer',
            name='calibration_visualizer',
            output='screen',
            parameters=[
                os.path.join(get_package_share_directory('object_pose_pkg'),
                             'config', 'object_pose.yaml'),
                {'calibration_json': calib_json,
                 'camera_frame': LaunchConfiguration('camera_frame')},
            ],
        ),

        # ── 2. VLM engine ─────────────────────────────────────────────
        Node(
            package='vlm_engine_pkg',
            executable='vlm_engine',
            name='vlm_robot_node',
            output='screen',
            parameters=[
                os.path.join(get_package_share_directory('vlm_engine_pkg'),
                             'config', 'vlm_engine.yaml'),
            ],
        ),

        # ── 3. FoundationPose coordinator ─────────────────────────────
        Node(
            package='foundationpose_pkg',
            executable='foundation_pose_coordinator',
            name='foundation_pose_coordinator',
            output='screen',
            parameters=[
                os.path.join(get_package_share_directory('foundationpose_pkg'),
                             'config', 'foundation_pose.yaml'),
            ],
        ),

        # ── 4. Kalman predictor ───────────────────────────────────────
        Node(
            package='kalman_predictor',
            executable='kalman_predictor_node',
            name='kalman_predictor_node',
            output='screen',
            parameters=[
                os.path.join(get_package_share_directory('kalman_predictor'),
                             'config', 'kalman_predictor.yaml'),
            ],
        ),

        # ── 5. Object pose RViz marker ────────────────────────────────
        Node(
            package='object_pose_pkg',
            executable='object_pose_marker_node',
            name='object_pose_marker_node',
            output='screen',
            parameters=[
                os.path.join(get_package_share_directory('object_pose_pkg'),
                             'config', 'object_pose.yaml'),
            ],
        ),

        # ── 6. Global planner ─────────────────────────────────────────
        Node(
            package='global_planner_pkg',
            executable='global_planner_node',
            name='global_planner_node',
            output='screen',
            parameters=[
                os.path.join(get_package_share_directory('global_planner_pkg'),
                             'config', 'global_planner.yaml'),
            ],
        ),

        # ── 7. UR5 RTDE controller ────────────────────────────────────
        Node(
            package='ur_rtde_control_pkg',
            executable='ur_rtde_controller_node',
            name='ur_rtde_controller_node',
            output='screen',
            parameters=[
                os.path.join(get_package_share_directory('ur_rtde_control_pkg'),
                             'config', 'ur_rtde_controller.yaml'),
                {
                    'robot_ip': LaunchConfiguration('robot_ip'),
                    'speed': LaunchConfiguration('speed'),
                    'acceleration': LaunchConfiguration('acceleration'),
                    'timeout_sec': LaunchConfiguration('timeout_sec'),
                },
            ],
        ),

        # ── 8. Robotiq 2F-140 gripper ─────────────────────────────────
        Node(
            package='gripper_pkg',
            executable='robotiq_2f140_node',
            name='robotiq_2f140_node',
            output='screen',
            parameters=[
                os.path.join(get_package_share_directory('gripper_pkg'),
                             'config', 'robotiq_2f140.yaml'),
                {'serial_port': LaunchConfiguration('gripper_port')},
            ],
        ),

        # ── 9. Workspace visualizer ───────────────────────────────────
        Node(
            package='ur_rtde_control_pkg',
            executable='workspace_visualizer',
            name='workspace_visualizer',
            output='screen',
            parameters=[
                {'global_planner_yaml': os.path.join(
                    get_package_share_directory('global_planner_pkg'),
                    'config', 'global_planner.yaml')},
            ],
        ),

    ])
