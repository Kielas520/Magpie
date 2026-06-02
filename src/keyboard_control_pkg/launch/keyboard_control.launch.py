from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('linear_step', default_value='0.01'),
        DeclareLaunchArgument('angular_step', default_value='0.02'),
        DeclareLaunchArgument('frame_id', default_value='base_link'),
        DeclareLaunchArgument('publish_rate', default_value='50.0'),

        Node(
            package='keyboard_control_pkg',
            executable='keyboard_control_node',
            name='keyboard_control_node',
            output='screen',
            parameters=[{
                'linear_step': LaunchConfiguration('linear_step'),
                'angular_step': LaunchConfiguration('angular_step'),
                'frame_id': LaunchConfiguration('frame_id'),
                'publish_rate': LaunchConfiguration('publish_rate'),
            }],
        ),
    ])
