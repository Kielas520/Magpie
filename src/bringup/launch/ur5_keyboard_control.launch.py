"""UR5 键盘控制 launch。

启动: UR5 驱动 + IK 适配器 + 键盘控制节点。

用法:
  ros2 launch bringup ur5_keyboard_control.launch.py robot_ip:=192.168.10.174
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
                    'launch_rviz': 'true',
                    'headless_mode': 'true',
                }.items(),
            )
        )
        actions.append(LogInfo(msg='[UR5] scaled_joint_trajectory_controller 默认激活'))
        actions.append(LogInfo(msg='[UR5] 等待控制器就绪后可使用键盘控制'))
    except PackageNotFoundError:
        actions.append(LogInfo(msg='[UR5] ur_robot_driver 未安装'))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot_ip', default_value='192.168.10.174',
                              description='UR5 控制柜 IP'),
        DeclareLaunchArgument('ur_type', default_value='ur5',
                              description='UR 型号'),
        DeclareLaunchArgument('linear_step', default_value='0.01',
                              description='键盘平移步长(m)'),
        DeclareLaunchArgument('angular_step', default_value='0.05',
                              description='键盘旋转步长(rad)'),

        # UR5 驱动
        OpaqueFunction(function=_get_ur_driver_actions),

        # IK 适配器 (Cartesian → Joint)
        Node(
            package='ruckig_pkg',
            executable='ur5_ik_adapter_node',
            name='ur5_ik_adapter_node',
            output='screen',
            parameters=[{'motion_duration_sec': 3.0, 'timeout_sec': 30.0}],
        ),

        # 键盘控制 (需要终端 TTY，请直接在 ros2 launch 终端里操作)
        Node(
            package='keyboard_control_pkg',
            executable='keyboard_control_node',
            name='ur5_keyboard_control_node',
            output='screen',
            parameters=[{
                'linear_step': LaunchConfiguration('linear_step'),
                'angular_step': LaunchConfiguration('angular_step'),
                'frame_id': 'base_link',
                'ee_frame': 'tool0',
            }],
        ),
    ])
