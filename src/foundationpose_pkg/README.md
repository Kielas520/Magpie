# foundationpose_pkg

FoundationPose 6-DoF 位姿估计 — 通过 ZMQ 协议与远程 FoundationPose 推理服务通信，实现基于 RGB-D 的 6-DoF 物体位姿估计 (含姿态朝向)。

## Overview

`foundationpose_pkg` 作为 `object_pose_pkg` 的升级方案，提供完整的 6-DoF 位姿 (位置 + 朝向) 而非仅 3-DoF 位置。通过 ZMQ REQ/REP 与远程 FoundationPose C++ 服务器通信，支持 init/update/release 会话模型，输出 PoseStamped 和 TF。

## Dependencies

- ROS: `rclpy`, `sensor_msgs`, `geometry_msgs`, `cv_bridge`, `message_filters`, `tf2_ros`
- Python: `zmq`, `numpy`, `opencv-python`

## Interfaces

| Topic | Type | Direction | Description |
|-------|------|-----------|-------------|
| `/camera/color/image_raw` | `Image` | Sub | 彩色图像 |
| `/camera/depth/image_raw` | `Image` | Sub | 深度图像 |
| `/camera/color/camera_info` | `CameraInfo` | Sub | 相机内参 |
| `/foundation_pose/pose` | `PoseStamped` | Pub | 估计的 6-DoF 位姿 |
| TF | `TransformStamped` | Pub | 物体位姿 TF (可选) |

## Usage

```bash
ros2 run foundationpose_pkg foundation_pose_node \
  --ros-args -p zmq_server:=tcp://192.168.1.100:5555 \
              -p text_prompt:="yellow cup" \
              -p mesh_path:=/path/to/mesh.obj
```

## ZMQ 通信协议

| 命令 | 帧数 | 说明 |
|------|------|------|
| `init` | 4-part | JSON + mesh bytes + JPEG RGB + uint16 depth |
| `update` | 3-part | JSON + JPEG RGB + uint16 depth |
| `release` | 1-part | JSON |

## Key Parameters

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `zmq_server` | `tcp://127.0.0.1:5555` | FoundationPose 服务端地址 |
| `text_prompt` | "" | 初始化文本提示 |
| `mesh_path` | "" | 物体 .obj 网格文件路径 |
| `pose_frame_id` | `camera_link` | 输出位姿 frame_id |
| `publish_tf` | false | 是否发布 TF |

## 与 object_pose_pkg 的区别

| 特性 | object_pose_pkg | foundationpose_pkg |
|------|-----------------|-------------------|
| 位姿 | 3-DoF (XYZ, 朝向固定) | 6-DoF (XYZ + 方向四元数) |
| 方式 | 深度投影 + TF 变换 | 远程 FoundationPose 推理 |
| 网格 | 不需要 | 需要 .obj 文件 |
| 状态 | 当前使用 | 后续替换方案 |

## Key Files

```
foundationpose_pkg/
├── foundationpose_pkg/
│   ├── foundation_pose_node.py               # 主 ROS 节点
│   └── remote_foundation_pose_client.py      # ZMQ 客户端
└── wsh_fdt_client/                            # 离线测试客户端 (不依赖 ROS)
    ├── remote_client.py
    └── run_client.py
```
