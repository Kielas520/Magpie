"""全流程 launch：Kinect + VLM + Tracking + 位姿 + 动作执行 + UR5 真机控制。

启动全部节点后执行:
  python3 scripts/terminal_vlm.py "找到盒子的位置"

数据流:
  VLM bbox → tracking (CSRT) → object_pose (3D) → action_executor → /execute_pose action
                   → execute_pose_action_node → target_ee_pose (topic)
                   → ruckig_pose_trajectory_node → /servo_node/delta_twist_cmds
                   → moveit_servo → /forward_position_controller/commands → UR5

用法:
  source install/setup.bash
  ros2 launch bringup full_pipeline_ur5.launch.py robot_ip:=192.168.10.174
"""

from ament_index_python.packages import get_package_share_path, PackageNotFoundError
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _get_ur_driver_actions(context, calib_json_str):
    actions = []
    robot_ip = LaunchConfiguration('robot_ip')
    ur_type = LaunchConfiguration('ur_type')

    try:
        ur_pkg_share = get_package_share_path('ur_robot_driver')
        ur_launch_path = str(ur_pkg_share / 'launch/ur_control.launch.py')
        actions.append(LogInfo(msg='[UR5] 加载 UR 驱动'))

        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(ur_launch_path),
                launch_arguments={
                    'robot_ip': robot_ip,
                    'ur_type': ur_type,
                    'launch_rviz': 'false',
                }.items(),
            )
        )
        actions.append(
            TimerAction(
                period=3.0,
                actions=[
                    Node(
                        package='controller_manager',
                        executable='spawner',
                        arguments=['forward_position_controller'],
                        parameters=[{'controller_manager': '/controller_manager'}],
                    ),
                ],
            )
        )
    except PackageNotFoundError:
        actions.append(LogInfo(msg='[UR5] ur_robot_driver 未安装，请先执行: sudo apt install ros-humble-ur-robot-driver'))

    return actions


def generate_launch_description():
    calib_json = str(get_package_share_path('object_pose_pkg') / 'json/2026-06-01_01-34-09_calibration_cambase.json')

    robot_ip_arg = DeclareLaunchArgument(
        'robot_ip', default_value='192.168.10.174',
        description='UR5 控制柜 IP 地址',
    )
    ur_type_arg = DeclareLaunchArgument(
        'ur_type', default_value='ur5',
        description='UR 型号',
    )

    return LaunchDescription([
        robot_ip_arg,
        ur_type_arg,

        # ── 0. UR5 驱动 + forward_position_controller spawn ───────────
        OpaqueFunction(function=lambda ctx: _get_ur_driver_actions(ctx, calib_json)),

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

        # ── 8. Static TF: tool0 → right_arm_flange_link ─────────────
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='tool0_to_right_arm_flange_tf',
            arguments=['0', '0', '0', '0', '0', '0', '1',
                       'tool0', 'right_arm_flange_link'],
        ),

        # ── 9. ExecutePose Action 桥接 ─────────────────────────────────
        Node(
            package='ruckig_pkg',
            executable='execute_pose_action_node',
            name='execute_pose_action_node',
            output='screen',
        ),

        # ── 10. Ruckig 6-DOF Cartesian 轨迹插值 ──────────────────────
        Node(
            package='ruckig_pkg',
            executable='ruckig_pose_trajectory_node',
            name='RTJ_node',
            output='screen',
            parameters=[{
                'dof': 6,
                'max_velocity': [5.0, 5.0, 5.0, 5.0, 5.0, 5.0],
                'max_acceleration': [3.0, 3.0, 3.0, 3.0, 3.0, 3.0],
                'max_jerk': [6.0, 6.0, 6.0, 6.0, 6.0, 6.0],
                'control_cycle': 0.001,
                'max_output_queue_size': 5000,
                'use_axis_angle': False,
                'base_frame': 'base_link',
                'ee_frame': 'tool0',
                'servo_frame_id': 'base_link',
                'use_tf_for_initial_pose': True,
                'tf_timeout': 5.0,
                'enable_position_feedback': False,
                'position_feedback_rate': 10.0,
                'velocity_scale_factor': 2.5,
            }],
        ),

        # ── 11. MoveIt Servo ──────────────────────────────────────────
        Node(
            package='moveit_servo',
            executable='servo_node_main',
            name='servo_node',
            output='screen',
            parameters=[
                str(get_package_share_path('bringup') / 'config/ur_servo.yaml'),
            ],
        ),

        # ── 12. Robotiq 2F-140 夹爪控制 ──────────────────────────────
        # 安装: sudo apt install ros-humble-robotiq-controllers
        # 取消下方注释（stroke=0.140m）
        #
        # Node(
        #     package='robotiq_controllers',
        #     executable='robotiq_2f_140_action_server',
        #     name='robotiq_gripper_node',
        #     output='screen',
        #     parameters=[{
        #         'comport': '/dev/ttyUSB0',
        #         'baud': 115200,
        #         'stroke': 0.140,
        #     }],
        #     remappings=[
        #         ('/gripper', '/gripper_cmd'),
        #     ],
        # ),

    ])
