from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "zmq_server",
                default_value="tcp://127.0.0.1:5555",
                description="FoundationPose ZMQ 服务端地址",
            ),
            DeclareLaunchArgument(
                "zmq_timeout_ms",
                default_value="5000",
                description="ZMQ 收发超时（毫秒）",
            ),
            DeclareLaunchArgument(
                "text_prompt",
                default_value="",
                description="初始化文本提示词（与服务端一致）",
            ),
            DeclareLaunchArgument(
                "mesh_path",
                default_value="",
                description="mesh 文件名（相对 share/meshes）或绝对路径",
            ),
            DeclareLaunchArgument(
                "color_topic",
                default_value="/camera/color/image_raw",
                description="彩色图像话题",
            ),
            DeclareLaunchArgument(
                "depth_topic",
                default_value="/camera/depth/image_raw",
                description="深度图像话题（与彩色对齐、同分辨率）",
            ),
            DeclareLaunchArgument(
                "camera_info_topic",
                default_value="/camera/color/camera_info",
                description="相机内参（建议与对齐深度配套的彩色 camera_info）",
            ),
            DeclareLaunchArgument(
                "pose_topic",
                default_value="/foundation_pose/pose",
                description="输出 PoseStamped 话题",
            ),
            DeclareLaunchArgument(
                "pose_frame_id",
                default_value="camera_link",
                description="输出位姿的 frame_id",
            ),
            DeclareLaunchArgument(
                "publish_tf",
                default_value="false",
                description="是否发布 pose_frame_id -> object_frame_id 的 TF",
            ),
            DeclareLaunchArgument(
                "object_frame_id",
                default_value="foundation_pose_object",
                description="物体 TF child frame",
            ),
            DeclareLaunchArgument(
                "sync_slop_sec",
                default_value="0.05",
                description="彩色与深度近似时间同步容差（秒）",
            ),
            DeclareLaunchArgument(
                "depth_scale_to_mm",
                default_value="1000.0",
                description="深度为 32FC1（米）时乘以该系数再转 uint16（默认毫米）",
            ),
            Node(
                package="foundationpose_pkg",
                executable="foundation_pose_node",
                name="foundation_pose_node",
                output="screen",
                parameters=[
                    {
                        "zmq_server": LaunchConfiguration("zmq_server"),
                        "zmq_timeout_ms": ParameterValue(
                            LaunchConfiguration("zmq_timeout_ms"), value_type=int
                        ),
                        "text_prompt": LaunchConfiguration("text_prompt"),
                        "mesh_path": LaunchConfiguration("mesh_path"),
                        "color_topic": LaunchConfiguration("color_topic"),
                        "depth_topic": LaunchConfiguration("depth_topic"),
                        "camera_info_topic": LaunchConfiguration("camera_info_topic"),
                        "pose_topic": LaunchConfiguration("pose_topic"),
                        "pose_frame_id": LaunchConfiguration("pose_frame_id"),
                        "publish_tf": ParameterValue(
                            LaunchConfiguration("publish_tf"), value_type=bool
                        ),
                        "object_frame_id": LaunchConfiguration("object_frame_id"),
                        "sync_slop_sec": ParameterValue(
                            LaunchConfiguration("sync_slop_sec"), value_type=float
                        ),
                        "depth_scale_to_mm": ParameterValue(
                            LaunchConfiguration("depth_scale_to_mm"), value_type=float
                        ),
                    }
                ],
            ),
        ]
    )
