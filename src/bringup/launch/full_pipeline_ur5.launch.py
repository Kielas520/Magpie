"""全流程 launch：Kinect + VLM + Tracking + 位姿 + 动作执行 + UR5 真机控制。

架构：
  action_executor → /execute_pose (Action, PoseStamped)
      → ur5_ik_adapter_node (IK + Action bridge)
      → /scaled_joint_trajectory_controller/follow_joint_trajectory
      → UR5

用法:
  ros2 launch bringup full_pipeline_ur5.launch.py robot_ip:=192.168.10.174

干运行模式 (只计算不控制):
  ros2 launch bringup full_pipeline_ur5.launch.py dry_run:=true
"""

from ament_index_python.packages import get_package_share_path, PackageNotFoundError
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _get_ur_driver_actions(context):
    actions = []
    robot_ip = LaunchConfiguration('robot_ip')
    ur_type = LaunchConfiguration('ur_type')
    try:
        ur_pkg_share = get_package_share_path('ur_robot_driver')
        ur_launch_path = str(ur_pkg_share / 'launch/ur_control.launch.py')
        actions.append(LogInfo(msg='[UR5] 加载驱动'))
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(ur_launch_path),
                launch_arguments={
                    'robot_ip': robot_ip,
                    'ur_type': ur_type,
                    'launch_rviz': 'false',
                    'headless_mode': 'true',
                }.items(),
            )
        )
    except PackageNotFoundError:
        actions.append(LogInfo(msg='[UR5] ur_robot_driver 未安装'))
    return actions


def generate_launch_description():
    calib_json = str(get_package_share_path('object_pose_pkg')
                     / 'json/2026-06-01_01-34-09_calibration_cambase.json')

    return LaunchDescription([
        DeclareLaunchArgument('robot_ip', default_value='192.168.10.174',
                              description='UR5 控制柜 IP'),
        DeclareLaunchArgument('ur_type', default_value='ur5',
                              description='UR 型号'),
        DeclareLaunchArgument('dry_run', default_value='false',
                              description='干运行(只算不控/等待示教到位)'),
        DeclareLaunchArgument('motion_duration', default_value='4.0',
                              description='轨迹运动时长(s)'),
        DeclareLaunchArgument('launch_rviz', default_value='false',
                              description='启动 RViz'),
        DeclareLaunchArgument('gripper_port', default_value='/dev/ttyUSB0',
                              description='夹爪串口'),

        # ── 0. UR5 驱动 ─────────────────────────────────────────────
        OpaqueFunction(function=_get_ur_driver_actions),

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

        # ── 7. 物体位姿 RViz Marker ──────────────────────────────────
        Node(
            package='object_pose_pkg',
            executable='object_pose_marker_node',
            name='object_pose_marker_node',
            output='screen',
            parameters=[{'topic': '/object_pose/predicted'}],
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

        # ── 9. Static TF: tool0 → right_arm_flange_link ─────────────
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='tool0_to_right_arm_flange_tf',
            arguments=['0','0','0','0','0','0','1',
                       'tool0','right_arm_flange_link'],
        ),

        # ── 10. UR5 IK 适配器 ────────────────────────────────────────
        Node(
            package='ruckig_pkg',
            executable='ur5_ik_adapter_node',
            name='ur5_ik_adapter_node',
            output='screen',
            parameters=[{
                'dry_run': LaunchConfiguration('dry_run'),
                'motion_duration_sec': LaunchConfiguration('motion_duration'),
                'timeout_sec': 30.0,
            }],
        ),

        # ── 11. Robotiq 2F-140 夹爪 ──────────────────────────────────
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
