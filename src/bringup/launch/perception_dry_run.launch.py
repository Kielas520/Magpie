"""感知 + IK 干运行 launch（不上真机）。

启动相机、VLM、追踪、位姿、卡尔曼、动作执行器、IK 适配器(干运行模式)。
IK 计算后仅打印目标关节角度，不发送给机械臂。

用法:
  ros2 launch bringup perception_dry_run.launch.py
"""

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    calib_json = str(get_package_share_path('object_pose_pkg')
                     / 'json/2026-06-01_01-34-09_calibration_cambase.json')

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
            parameters=[{'calibration_json': calib_json, 'camera_frame': 'camera_base'}],
        ),

        # ── 3. VLM 引擎 ──────────────────────────────────────────────
        Node(
            package='vlm_engine_pkg',
            executable='vlm_engine',
            name='vlm_robot_node',
            output='screen',
        ),

        # ── 4. Tracking ──────────────────────────────────────────────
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
            parameters=[{'calibration_json': calib_json, 'camera_frame': 'camera_base'}],
        ),

        # ── 6. 卡尔曼预测器 ──────────────────────────────────────────
        Node(
            package='kalman_predictor',
            executable='kalman_predictor_node',
            name='kalman_predictor_node',
            output='screen',
        ),

        # ── 7. 物体位姿 Marker ───────────────────────────────────────
        Node(
            package='object_pose_pkg',
            executable='object_pose_marker_node',
            name='object_pose_marker_node',
            output='screen',
            parameters=[{'topic': '/object_pose/predicted'}],
        ),

        # ── 7.5. 模拟机械臂 TF (干运行需要末端位姿) ─────────────────
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            arguments=['0.4', '0.0', '0.5',
                       '0.500', '0.691', '0.433', '0.291',
                       'base_link', 'tool0'],
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            arguments=['0', '0', '0', '0', '0', '0', '1',
                       'tool0', 'right_arm_flange_link'],
        ),

        # ── 8. 动作执行器 ────────────────────────────────────────────
        Node(
            package='action_executor_pkg',
            executable='action_executor_node',
            name='action_executor_node',
            output='screen',
            parameters=[{
                'ee_down_orientation_x': 0.500,
                'ee_down_orientation_y': 0.691,
                'ee_down_orientation_z': 0.433,
                'ee_down_orientation_w': 0.291,
            }],
        ),

        # ── 9. UR5 IK 适配器 (干运行模式: 只打印不执行) ─────────────
        Node(
            package='ruckig_pkg',
            executable='ur5_ik_adapter_node',
            name='ur5_ik_adapter_node',
            output='screen',
            parameters=[{
                'dry_run': True,
            }],
        ),

    ])
