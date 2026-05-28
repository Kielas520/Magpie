"""Launch file for Piper control node (piper_control_node)."""

import launch
import launch_ros.actions
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    can_port = LaunchConfiguration('can_port', default='can0')
    auto_enable = LaunchConfiguration('auto_enable', default='true')

    return launch.LaunchDescription([
        launch_ros.actions.Node(
            package='piper_control_pkg',
            executable='piper_control_node',
            name='piper_control_node',
            output='screen',
            parameters=[{
                'can_port': can_port,
                'auto_enable': auto_enable,
                'base_frame': 'base_link',
                'ee_frame': 'right_arm_flange_link',
                'move_speed_rate': 50,
                'move_mode': 0,          # 0=MOVE_P, 1=MOVE_J, 2=MOVE_L
                'pose_tolerance_xy': 0.01,   # meters
                'pose_tolerance_z': 0.01,    # meters
                'pose_tolerance_rpy': 0.05,  # radians
                'pose_timeout': 10.0,        # seconds
                'pose_poll_interval': 0.05,  # seconds
                'gripper_open_pos': 0.05,    # meters (fully open)
                'gripper_close_pos': 0.01,   # meters (fully closed)
                'gripper_effort': 1.0,       # N/m
            }],
            # Remap to match the existing synapath topic/action names
            remappings=[
                ('/execute_pose', '/execute_pose'),
                ('/gripper', '/gripper'),
            ],
        ),
    ])
