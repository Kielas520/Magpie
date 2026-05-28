# foundationpose_pkg — FoundationPose 6-DoF 位姿估计

## 概述

`foundationpose_pkg` 通过 ZMQ 协议与远程 **FoundationPose** 推理服务通信，实现基于 RGB-D 图像的 **6-DoF 物体位姿估计**（含姿态朝向），作为 object_pose_pkg 的升级替代方案。

## 基础信息

| 项目 | 说明 |
|------|------|
| 构建类型 | `ament_python` |
| Python 依赖 | `zmq`, `numpy`, `opencv-python` |
| ROS 依赖 | `rclpy`, `sensor_msgs`, `geometry_msgs`, `cv_bridge`, `message_filters`, `tf2_ros` |
| 通信方式 | ZMQ REQ/REP (TCP) |
| 启动入口 | `ros2 run foundationpose_pkg foundation_pose_node` |

## 文件结构

```
foundationpose_pkg/
├── foundationpose_pkg/
│   ├── foundation_pose_node.py               # 主 ROS 节点 (FoundationPoseNode)
│   └── remote_foundation_pose_client.py      # ZMQ 客户端（带错误处理）
└── wsh_fdt_client/                            # 离线测试客户端（不依赖 ROS）
    ├── remote_client.py                       # ZMQ 客户端（无错误处理版本）
    ├── run_client.py                          # 离线测试主循环
    └── README.md                              # 离线客户端使用说明
```

## 主节点：FoundationPoseNode

### 订阅
| 话题 | 类型 | 说明 |
|------|------|------|
| `/camera/color/image_raw` | `Image` | 彩色图像 |
| `/camera/depth/image_raw` | `Image` | 深度图像 |
| `/camera/color/camera_info` | `CameraInfo` | 相机内参 |

### 发布
| 话题 | 类型 | 说明 |
|------|------|------|
| `/foundation_pose/pose` | `PoseStamped` | 估计的 6-DoF 位姿 |
| TF (可选) | `TransformStamped` | 物体位姿 TF |

### 关键参数

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `zmq_server` | `tcp://127.0.0.1:5555` | FoundationPose 服务端地址 |
| `zmq_timeout_ms` | 5000 | ZMQ 超时 |
| `text_prompt` | "" | 初始化文本提示（如 "yellow cup"） |
| `mesh_path` | "" | 物体的 .obj 网格文件路径 |
| `depth_scale_to_mm` | 1000.0 | 深度缩放系数 |
| `pose_frame_id` | `camera_link` | 输出位姿的 frame_id |
| `publish_tf` | false | 是否发布 TF |
| `max_update_rate_hz` | 0.0 | 更新频率限制（0=无限制） |

## 工作流程

```
1. 首次收到同步的 RGB-D 帧：
   → 收到 camera_info (相机内参 K)
   → 加载 mesh 文件
   → client.init(text_prompt, cam_K, mesh, color, depth)
   → 服务端返回初始位姿 + bbox_corners

2. 后续帧：
   → client.update(color, depth)
   → 服务端返回 16 元素 flat 4x4 矩阵
   → 转换为 PoseStamped 发布
   → (可选) 发布 TF

3. 销毁时：
   → client.release() 释放服务端资源
```

## ZMQ 通信协议

### Init（4 部分多帧消息）
```
Frame 1: JSON {"cmd": "init", "session_id": "xxx", "width": w, "height": h,
                "text_prompt": "yellow cup", "cam_K": [[fx,0,cx],[0,fy,cy],[0,0,1]]}
Frame 2: mesh.obj 文件的原始字节
Frame 3: JPEG 编码的彩色图
Frame 4: uint16 raw 深度图

Response: {"status": "ok", "pose": [...16 elements...], "bbox": [...]}
```

### Update（3 部分多帧消息）
```
Frame 1: JSON {"cmd": "update", "session_id": "xxx", "width": w, "height": h}
Frame 2: JPEG 彩色图
Frame 3: uint16 raw 深度图

Response: {"status": "ok", "pose": [16 elements]}
```

### Release
```
JSON {"cmd": "release", "session_id": "xxx"}
Response: {"status": "ok"}
```

## RemoteFoundationPoseClient

### 两种实现

| 文件 | 位置 | 特性 |
|------|------|------|
| `foundationpose_pkg/remote_foundation_pose_client.py` | ROS 节点使用 | 完整 try/except 错误处理 |
| `wsh_fdt_client/remote_client.py` | 离线脚本使用 | 无错误处理，异常直接抛出 |

### 关键方法

```python
client.init(text_prompt, cam_k, mesh_file, color_frame, depth_frame)
  → (bool, reply_dict)

client.update(color_frame, depth_frame)
  → (bool, pose_tuple_16_or_None, reply_dict)

client.release()
  → (bool, reply_dict)
```

## 与 object_pose_pkg 的区别

| 特性 | object_pose_pkg | foundationpose_pkg |
|------|-----------------|-------------------|
| 位姿 | 3-DoF (XYZ, 朝向固定) | 6-DoF (XYZ + 方向四元数) |
| 方式 | 深度图投影 + TF | 远程推理服务（FoundationPose 算法） |
| 网格 | 不需要 | 需要 .obj 文件 |
| 姿态 | 固定 (0,0,0,1) | 从推理服务获取真实朝向 |
| 状态 | 当前使用 | 后续替换方案 |

> 代码中存在 TODO 注释：`#TODO:这里后续会用foundation_pose_node.py进行替换`

## 离线测试 (wsh_fdt_client)

独立的 Python 脚本（不依赖 ROS），用于直接测试 FoundationPose 服务器：

```bash
python scripts/wsh_fdt_client/run_client.py \
  --server tcp://192.168.1.100:5555 \
  --prompt yellow \
  --mesh /path/to/scaled_mesh.obj \
  --device-index 0 \
  --show
```

依赖外部模块：`looptick`, `logger`, `rgbd_cam`, `vis`（未包含在本包中）。
