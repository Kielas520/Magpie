"""UR5 键盘控制 launch (RTDE)。

启动: UR5 驱动(headless, TF冗余) + RTDE 控制器 + 键盘控制节点。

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
        actions.append(LogInfo(msg='[UR5] RTDE 控制器将接管运动控制'))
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
        DeclareLaunchArgument('rtde_speed', default_value='0.25',
                               description='moveL 线速度 (m/s)'),
        DeclareLaunchArgument('rtde_accel', default_value='1.2',
                               description='moveL 加速度 (m/s²)'),
        DeclareLaunchArgument('rtde_timeout', default_value='10.0',
                               description='单次 moveTo 超时 (s)'),

        # UR5 驱动
        OpaqueFunction(function=_get_ur_driver_actions),

        # RTDE 控制器 (moveL/stopL)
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
