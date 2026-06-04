# magpie_bringup

Magpie 全流程启动包 — 提供一键 launch 文件启动完整感知-执行链路: Kinect 相机 + VLM + 追踪 + 位姿 + Kalman 预测 + 动作执行 + UR5 RTDE 控制 + 夹爪。

## Overview

将 Magpie 系统的所有节点编排在一个 ROS 2 launch 文件中，支持参数化配置机器人 IP、速度、夹爪串口等。当前支持 UR5 + Azure Kinect + Robotiq 2F-140 夹爪配置。

## Usage

```bash
# 默认启动 (UR5 at 192.168.10.174)
ros2 launch magpie_bringup full_pipeline_ur5.launch.py

# 指定 IP 和速度
ros2 launch magpie_bringup full_pipeline_ur5.launch.py \
  robot_ip:=192.168.10.174 \
  gripper_port:=/dev/ttyUSB0 \
  rtde_speed:=0.5 \
  rtde_accel:=2.0 \
  rtde_timeout:=30.0
```

## Launch Arguments

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `robot_ip` | `192.168.10.174` | UR5 控制柜 IP |
| `gripper_port` | `/dev/ttyUSB0` | 夹爪串口 |
| `rtde_speed` | `0.50` | moveL 线速度 (m/s) |
| `rtde_accel` | `1.2` | moveL 加速度 (m/s²) |
| `rtde_timeout` | `30.0` | 单次 moveTo 超时 (s) |

## Launched Nodes (顺序)

1. **Azure Kinect** — 相机驱动 (RGB-D, 30fps)
2. **calibration_visualizer** — RViz 标定可视化
3. **vlm_engine** — VLM 推理引擎
4. **local_tracking_node** — CSRT 2D 追踪
5. **object_pose_node** — 3D 位姿估计
6. **kalman_predictor_node** — Kalman 滤波 + 前馈预测
7. **object_pose_marker_node** — RViz 物体位姿 Marker
8. **action_executor_node** — 动作执行引擎 (订阅 `/object_pose/predicted`)
9. **ur_rtde_controller_node** — UR5 RTDE 笛卡尔控制
10. **robotiq_2f140_node** — Robotiq 2F-140 夹爪

## Key Files

```
magpie_bringup/
├── launch/
│   └── full_pipeline_ur5.launch.py   # 全流程 launch
├── config/
├── CMakeLists.txt
└── package.xml
```
