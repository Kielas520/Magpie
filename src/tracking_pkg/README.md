# tracking_pkg

视觉追踪 — 对 VLM 检测到的物体进行持续的 2D 边界框追踪。提供本地 OpenCV CSRT 和远程 PyTracking 深度学习两种实现。

## Overview

`tracking_pkg` 接收 VLM 输出的物体 bbox，为每个物体创建独立的追踪器，持续发布追踪结果 (bbox + 物体名) 供 `object_pose_pkg` 转换为 3D 位姿。本地实现使用 OpenCV CSRT 算法，远程实现通过 ZMQ TCP 调用外部 PyTracking 深度学习服务器。

## Dependencies

- ROS: `rclpy`, `sensor_msgs`, `cv_bridge`, `magpie_interfaces`
- Python: `pyzmq`

## Interfaces

| Topic/Service | Type | Direction | Description |
|---------------|------|-----------|-------------|
| `/tracking/start` | `StartTracking` (srv) | Server | 传入图像+物体名+bbox，启动多目标追踪 |
| `/tracking/stop` | `StopTracking` (srv) | Server | 停止指定会话或全部追踪 |
| `/tracking/result` | `TrackingResult` | Pub | 实时发布所有追踪结果 (bbox + 物体名) |
| `/tracking/debug_image` | `sensor_msgs/Image` | Pub | 标注追踪框的调试图像 |
| `/camera/color/image_raw` | `sensor_msgs/Image` | Sub | 相机彩色图像 (本地追踪) |

## Usage

```bash
# 本地 CSRT 追踪
ros2 run tracking_pkg local_tracking_node

# 远程 PyTracking 追踪
ros2 run tracking_pkg remote_tracking_node \
  --ros-args -p tracker_address:=tcp://192.168.1.90:5555
```

## 两种实现对比

| 特性 | local_tracking_node | remote_tracking_node |
|------|---------------------|----------------------|
| 算法 | OpenCV CSRT | PyTracking (远程深度学习) |
| 通信 | 进程内 | ZMQ TCP |
| 默认地址 | - | `tcp://192.168.1.90:5555` |

## Key Files

```
tracking_pkg/
├── tracking_pkg/
│   ├── local_tracking_node.py       # 本地 CSRT 追踪节点
│   ├── remote_tracking_node.py      # 远程 PyTracking 追踪节点
│   ├── zmq_tracker_interface.py     # ZMQ 远程追踪器接口
│   └── core/
│       └── multi_tracker.py         # 多目标追踪模块 (ROS 无关)
```
