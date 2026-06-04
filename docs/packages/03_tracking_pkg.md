# tracking_pkg — 视觉追踪

## 概述

`tracking_pkg` 负责对 VLM 检测到的物体进行**持续的视觉追踪**，输出每个物体的 2D 边界框。提供两种实现：本地 OpenCV CSRT 追踪和远程 PyTracking 深度学习追踪。

## 基础信息

| 项目 | 说明 |
|------|------|
| 构建类型 | `ament_python` |
| Python 依赖 | `pyzmq` |
| ROS 依赖 | `rclpy`, `sensor_msgs`, `cv_bridge`, `magpie_interfaces` |
| 启动入口 | `local_tracking_node` / `remote_tracking_node` |

## 文件结构

```
tracking_pkg/
├── tracking_pkg/
│   ├── local_tracking_node.py       # 本地 CSRT 追踪节点 (TrackingNode)
│   ├── remote_tracking_node.py      # 远程 PyTracking 追踪节点 (TrackerServiceNode)
│   ├── zmq_tracker_interface.py     # ZMQ 远程追踪器（无超时版）
│   └── core/
│       └── multi_tracker.py         # 与 ROS 解耦的多目标追踪模块 (MultiTrackerModule)
```

## 两种实现对比

| 特性 | local_tracking_node | remote_tracking_node |
|------|---------------------|----------------------|
| 追踪算法 | OpenCV CSRT | PyTracking（远程深度学习服务） |
| 通信方式 | 进程内直接调用 | ZMQ TCP 通信 |
| 默认服务器地址 | 无 | `tcp://192.168.1.90:5555` |
| 启动命令 | `ros2 run tracking_pkg local_tracking_node` | `ros2 run tracking_pkg remote_tracking_node` |
| 配套服务 | pytracking-fix (git submodule) | pytracking-fix 远程服务端 |

## 接口设计（两个节点相同）

### 服务端
| 服务 | 说明 |
|------|------|
| `/tracking/start` | 传入图像帧 + 物体名列表 + bbox 列表，启动多目标追踪 |
| `/tracking/stop` | 停止指定会话或全部追踪 |

### 发布
| 话题 | 说明 |
|------|------|
| `/tracking/result` | 实时发布所有追踪会话的结果（bbox + 物体名） |
| `/tracking/debug_image` | 标注追踪框的调试图像 |

## 本地追踪节点 (`TrackingNode`)

### 参数
| 参数 | 默认值 | 说明 |
|------|--------|------|
| `update_rate` | 30.0 Hz | 追踪更新频率 |

### 工作流程

```
1. 订阅 /camera/color/image_raw 获取实时帧
2. 收到 /tracking/start 请求 → 提取 frame + bbox 列表
3. 为每个 bbox 创建 OpenCV CSRT 追踪器并初始化
4. 定时器回调中更新所有追踪器 → 发布 TrackingResult
5. 标注调试帧 → 发布 /tracking/debug_image
```

## 远程追踪节点 (`TrackerServiceNode`)

### 参数
| 参数 | 默认值 | 说明 |
|------|--------|------|
| `tracker_address` | `tcp://192.168.1.90:5555` | PyTracking 服务器地址 |
| `update_rate` | 30.0 Hz | 追踪更新频率 |
| `zmq_timeout_ms` | 8000 ms | ZMQ 收发超时 |
| `init_retry_count` | 2 | 初始化重试次数 |

### RemoteTracker ZMQ 协议

与 pytracking-fix 服务端通过 ZMQ REQ/REP 通信：

**Init:**
```
发送: {"cmd": "init", "bbox": [x,y,w,h], "session_id": "xxx"} + JPEG 帧
响应: {"status": "ok", ...}
```

**Update:**
```
发送: {"cmd": "update", "session_id": "xxx"} + JPEG 帧
响应: {"status": "ok", "bbox": [x,y,w,h]}
```

**Release:**
```
发送: {"cmd": "release", "session_id": "xxx"}
响应: {"status": "ok"}
```

## MultiTrackerModule (`core/multi_tracker.py`)

- ROS 无关的纯算法层，可直接用于单元测试
- 管理多个 OpenCV 单目标追踪器
- 支持 CSRT / KCF / MIL 三种追踪器
- 兼容不同 OpenCV 版本（legacy 模块）
