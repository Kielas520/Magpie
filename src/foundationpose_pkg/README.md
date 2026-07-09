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
| `/foundation_pose/init` | `InitFoundationPose` | Srv | 初始化物体跟踪 |
| `/object_pose/target` | `ObjectPoseArray` | Pub | FoundationPose 估计的 6-DoF 位姿 |
| `/object_pose/cutie_pos` | `ObjectPoseArray` | Pub | Cutie 2D 跟踪 + 深度投影位置 |

## Usage

```bash
# Coordinator 模式（推荐）
PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True ros2 run foundationpose_pkg foundation_pose_coordinator \
  --ros-args -p camera_frame:=rgb_camera_link \
             -p samhq_url:=http://192.168.10.242:9003 \
             -p fp_address:=tcp://192.168.10.242:5555 \
             -p hunyuan3d_url:=http://192.168.10.242:18081 \
             -p cutie_max_internal_size:=480

# 全分辨率模式 (VRAM > 24G 时可用)
PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True ros2 run foundationpose_pkg foundation_pose_coordinator \
  --ros-args -p camera_frame:=rgb_camera_link \
             -p samhq_url:=http://192.168.10.242:9003 \
             -p fp_address:=tcp://192.168.10.242:5555 \
             -p hunyuan3d_url:=http://192.168.10.242:18081 \
             -p cutie_max_internal_size:=-1

# Launch 模式（一键启动全流程）
ros2 launch foundationpose_pkg foundation_pose.launch.py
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
| `fp_address` | `tcp://192.168.10.242:5555` | FoundationPose ZMQ 地址 |
| `samhq_url` | `http://192.168.10.242:9003` | SAM-HQ HTTP 地址 |
| `hunyuan3d_url` | `http://192.168.10.242:18081` | Hunyuan3D HTTP 地址 |
| `camera_frame` | `rgb_camera_link` | 相机坐标系名称 |
| `cutie_max_internal_size` | `480` | Cutie 内部缩放尺寸 (-1 = 原始分辨率) |
| `cutie_seg_threshold` | `0.1` | Cutie 分割阈值 |
| `fp_interval` | `0.2` | FoundationPose 跟踪间隔 (秒) |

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
│   ├── foundation_pose_coordinator.py     # 主 ROS 协调节点 (Cutie + FP)
│   ├── cutie_engine.py                    # Cutie VOS 跟踪引擎
│   ├── fp_client.py                       # FoundationPose ZMQ 客户端
│   ├── samhq_client.py                    # SAM-HQ HTTP 客户端
│   ├── hunyuan3d_client.py                # Hunyuan3D HTTP 客户端
│   └── glb_utils.py                       # Mesh 缓存/转换工具
├── cutie/                                 # Cutie 模型 (上游库)
├── launch/
│   └── foundation_pose.launch.py          # 全流程 launch 文件
└── meshes/                                # Mesh 缓存目录
```
