# kalman_predictor

物体 3D 位姿 Kalman 滤波 + 前馈预测 — 对 `/object_pose/target` 中每个物体做 6 维恒定速度 Kalman 滤波，平滑抖动，按预测档位外推位姿补偿系统延迟。

## Overview

传送带场景下，从相机拍到物体到机械臂真正运动有 100-250ms 系统延迟，CSRT 追踪输出的是"上一帧位置"。本节点插入在 `object_pose_pkg` 和 `action_executor_pkg` 之间，对每个物体维护 6 维 CV Kalman 滤波器 (`[px, py, pz, vx, vy, vz]`)，先滤波平滑噪声，再根据预测模式叠加前馈提前量。同时检测追踪跳变 (CSRT 丢帧乱跟)，位姿跳变超阈值自动重启滤波器。

## Dependencies

- ROS: `rclpy`, `magpie_interfaces`
- Python: `numpy`

## Interfaces

| Topic | Type | Direction | Description |
|-------|------|-----------|-------------|
| `/object_pose/target` | `ObjectPoseArray` | Sub | 原始 3D 位姿 |
| `/object_pose/predicted` | `ObjectPoseArray` | Pub | 滤波 + 预测后的 3D 位姿 |

## Usage

```bash
ros2 launch kalman_predictor kalman_predictor.launch.py
ros2 run kalman_predictor kalman_predictor_node \
  --ros-args -p predict_mode:=hybrid -p manual_predict_time:=0.1
```

接入主链路:
```bash
# 原有链路不变, 插入预测节点, action_executor 指向 predicted
ros2 launch kalman_predictor kalman_predictor.launch.py
ros2 run action_executor_pkg action_executor_node \
  --ros-args -p pose_topic:=/object_pose/predicted \
              -p state_pose_topic:=/object_pose/target
```

## 预测模式

| 模式 | 含义 | 适用场景 |
|------|------|----------|
| `none` | 不预测，仅滤波平滑 | 静止物体 |
| `manual` | 固定提前量 | 已知固定系统延迟 |
| `auto` | 提前量 = 实际 dt | 消息间隔稳定 |
| `hybrid` | `manual_predict_time + system_delay` | 推荐默认 |

## Key Parameters

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `predict_mode` | `hybrid` | 预测档位 |
| `manual_predict_time` | 0.1 s | 手动前馈时间 |
| `lost_timeout_sec` | 0.5 s | 物体丢失判定阈值 |
| `publish_rate` | 30.0 Hz | 输出发布频率 |
| `q_pos` | 0.001 | 位置过程噪声 |
| `q_vel` | 0.1 | 速度过程噪声 |
| `r_xyz` | 0.005 | 测量噪声 |
| `max_jump_dist` | 0.15 m | 位姿跳变阻断阈值 |

## Key Files

```
kalman_predictor/
├── kalman_predictor/
│   ├── kalman3D.py              # 6 维 CV Kalman 滤波器 + 状态机
│   └── kalman_predictor_node.py # ROS 2 节点
├── config/kalman_predictor.yaml
└── launch/kalman_predictor.launch.py
```
