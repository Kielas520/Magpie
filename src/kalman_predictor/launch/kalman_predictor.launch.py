import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    # 获取功能包的共享数据路径
    pkg_share = get_package_share_directory('kalman_predictor')
    
    # 默认的 YAML 参数文件路径
    default_yaml_path = os.path.join(pkg_share, 'config', 'kalman_predictor.yaml')
    
    # 声明 Launch 参数，允许在命令行中覆盖参数文件路径
    params_file_arg = DeclareLaunchArgument(
        'params_file',
        default_value=default_yaml_path,
        description='Full path to the ROS 2 parameters file to use for the kalman predictor node'
    )

    # 定义卡尔曼预测器节点
    kalman_predictor_node = Node(
        package='kalman_predictor',
        executable='kalman_predictor_node',
        name='kalman_predictor_node',
        output='screen',
        parameters=[LaunchConfiguration('params_file')]
    )

    return LaunchDescription([
        params_file_arg,
        kalman_predictor_node
    ])