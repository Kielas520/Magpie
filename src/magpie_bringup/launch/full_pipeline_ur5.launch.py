"""全流程 launch：Kinect + VLM + Tracking + 位姿 + 动作执行 + UR5 RTDE 控制。

架构：
  action_executor → /execute_pose (Action, PoseStamped)
      → ur_rtde_controller_node (moveL / stopL + TF: base_link→right_arm_flange_link)
      → TCP:30004 (RTDE 500Hz)
      → UR5 内置 IK + 轨迹规划

不再依赖 ur_robot_driver，TF 由 ur_rtde_controller_node 直接从 RTDE 反馈发布。

用法:
  ros2 launch magpie_bringup full_pipeline_ur5.launch.py robot_ip:=192.168.10.174

调整速度:
  ros2 launch magpie_bringup full_pipeline_ur5.launch.py robot_ip:=192.168.10.174 \
    rtde_speed:=0.5 rtde_accel:=2.0
"""

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    calib_json = str(get_package_share_path('object_pose_pkg')
                     / 'json/2026-06-03_22-33-07_calibration_cambase.json')

    return LaunchDescription([
        DeclareLaunchArgument('robot_ip', default_value='192.168.10.174',
                              description='UR5 控制柜 IP'),
        DeclareLaunchArgument('gripper_port', default_value='/dev/ttyUSB0',
                               description='夹爪串口'),
        DeclareLaunchArgument('rtde_speed', default_value='0.50',
                                description='moveL 线速度 (m/s)'),
        DeclareLaunchArgument('rtde_accel', default_value='1.2',
                               description='moveL 加速度 (m/s²)'),
        DeclareLaunchArgument('rtde_timeout', default_value='30.0',
                               description='单次 moveTo 超时 (s)'),

        # ── 0. Kinect ────────────────────────────────────────────────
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
                ('depth_to_rgb/image_raw', '/camera/depth/image_raw'),
                ('depth_to_rgb/camera_info', '/camera/depth/camera_info'),
            ],
        ),

        # ── 1. 标定可视化 ────────────────────────────────────────────
        Node(
            package='object_pose_pkg',
            executable='calibration_visualizer',
            name='calibration_visualizer',
            output='screen',
            parameters=[{'calibration_json': calib_json, 'camera_frame': 'camera_base'}],
        ),

        # ── 2. VLM 引擎 ──────────────────────────────────────────────
        Node(
            package='vlm_engine_pkg',
            executable='vlm_engine',
            name='vlm_robot_node',
            output='screen',
        ),

        # ── 3. Tracking ──────────────────────────────────────────────
        Node(
            package='tracking_pkg',
            executable='local_tracking_node',
            name='local_tracking_node',
            output='screen',
        ),

        # ── 4. 物体位姿 ──────────────────────────────────────────────
        Node(
            package='object_pose_pkg',
            executable='object_pose_node',
            name='object_pose_node',
            output='screen',
            parameters=[{'calibration_json': calib_json, 'camera_frame': 'camera_base'}],
        ),

        # ── 5. 卡尔曼预测器 ──────────────────────────────────────────
        Node(
            package='kalman_predictor',
            executable='kalman_predictor_node',
            name='kalman_predictor_node',
            output='screen',
        ),

        # ── 6. 物体位姿 RViz Marker ──────────────────────────────────
        Node(
            package='object_pose_pkg',
            executable='object_pose_marker_node',
            name='object_pose_marker_node',
            output='screen',
            parameters=[{'topic': '/object_pose/predicted'}],
        ),

        # ── 7. 动作执行器 ────────────────────────────────────────────
        Node(
            package='action_executor_pkg',
            executable='action_executor_node',
            name='action_executor_node',
            output='screen',
            parameters=[{
                'ee_down_orientation_x': 0.0,
                'ee_down_orientation_y': 1.0,
                'ee_down_orientation_z': 0.0,
                'ee_down_orientation_w': 0.0,
                'move_to_tracking_timeout_sec': 20.0,
                'move_to_z_offset': 0.22,
                'move_to_z_min_clamp': 0.40,
                'grip_z_clamp': 0.24,
            }],
        ),

        # ── 8. UR5 RTDE 控制器 (TF + moveL) ──────────────────────────
        Node(
            package='ur_rtde_control_pkg',
            executable='ur_rtde_controller_node',
            name='ur_rtde_controller_node',
            output='screen',
            parameters=[{
                'robot_ip': LaunchConfiguration('robot_ip'),
                'speed': LaunchConfiguration('rtde_speed'),
                'acceleration': LaunchConfiguration('rtde_accel'),
                'timeout_sec': LaunchConfiguration('rtde_timeout'),
            }],
        ),

        # ── 9. Robotiq 2F-140 夹爪 ──────────────────────────────────
        Node(
            package='gripper_pkg',
            executable='robotiq_2f140_node',
            name='robotiq_2f140_node',
            output='screen',
            parameters=[{
                'serial_port': LaunchConfiguration('gripper_port'),
                'baudrate': 115200,
                'slave_address': 9,
                'speed': 128,
                'force': 128,
            }],
        ),

    ])
