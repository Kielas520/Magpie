# Magpie

> **基于 VLM 的自然语言驱动机器人操作系统**
>
> ROS 2 Humble &nbsp;|&nbsp; UR5 &nbsp;|&nbsp; Robotiq 2F-140 &nbsp;|&nbsp; Azure Kinect DK &nbsp;|&nbsp; OSTrack &nbsp;|&nbsp; Kalman 滤波

---

## 概述

Magpie 是一个端到端的机器人操控系统，将自然语言指令转化为物理动作。用户输入指令（如"把红色杯子放到蓝色篮子里"），VLM 多模态大模型将其分解为可执行的任务图，UR5 机械臂在持续视觉反馈的闭环中完成跟踪、逼近、抓取、释放的全流程。

系统运行在单台 Ubuntu 22.04 工作站上。感知层由 Azure Kinect DK 提供 30 FPS 同步 RGB-D。决策层（`global_planner_pkg`）采用纯 Topic 驱动的状态机架构，彻底摆脱 ROS Action 的同步阻塞。机械臂通过 RTDE 直连控制（500Hz servoL/moveL），不依赖 MoveIt 和 `ur_robot_driver`。内置 6 自由度 CV Kalman 滤波器补偿感知到执行的系统延迟，ConvexHull 工作空间凸包约束提供硬安全边界。

### 核心能力

- 自然语言 → 可执行任务图，支持 Qwen-VL / GLM-4V / 本地 vLLM
- OSTrack-256 多目标视觉跟踪（ViT-B 骨干，批量推理）
- 单目 RGB-D 3-DOF 位姿估计，深度分位数滤波
- 6-DOF Kalman 预测器，前馈外推补偿延迟
- 纯 Topic 状态机：GOHOME → IDLE → MOVING → GRIPPING → RELEASING
- 沿轴分解的逼近与下探逻辑，workspace 限位感知即时触发
- RTDE 直连控制（servoL 跟踪 / moveL 点到点）
- Robotiq 2F-140 夹爪串口控制
- 实验性：FoundationPose 6-DoF 客户端、语音指令桥接

---

## 系统架构

```
用户（文本指令）
  │
  │  /executor/task_json (Topic)
  ▼
┌──────────────────────────────────────────────────────────────────┐
│  VLM 推理引擎 (vlm_engine_pkg)                                   │
│  捕获 RGB 帧 → Qwen-VL API → JSON 任务图                         │
│  调用 /tracking/start 启动视觉追踪                               │
└────────────┬─────────────────────────┬───────────────────────────┘
             │                         │
    /tracking/start            /executor/task_json
    (Service)                  (Topic, String)
             │                         │
             ▼                         ▼
┌─────────────────────────┐  ┌──────────────────────────────────────┐
│  视觉追踪 (tracking_pkg) │  │  全局规划器 (global_planner_pkg)      │
│  OSTrack 批量推理        │  │  状态机调度核心                       │
│  /tracking/result (bbox) │  │  发布 /arm_cmd → UR5                 │
└───────────┬──────────────┘  │  发布 /gripper → Robotiq             │
            │                 └──────────────────┬───────────────────┘
            ▼                                    │
┌─────────────────────────┐              /arm_cmd (Topic, ArmCmd)
│  位姿估计                 │              mode=goto → moveL
│  (object_pose_pkg)       │              mode=track → servoL
│  深度 → 3D 反投影         │                       │
│  TF: camera_base→base_link│                      ▼
│  /object_pose/target     │     ┌──────────────────────────────────┐
└───────────┬──────────────┘     │  UR RTDE 控制器                  │
            │                    │  Ruckig 插值 +                   │
            ▼                    │  servoL/moveL over TCP:30004     │
┌─────────────────────────┐     │  TF: base_link → flange_link     │
│  Kalman 预测器            │     └──────────────────────────────────┘
│  6-DOF CV 滤波 +          │
│  前馈预测                 │
│  /object_pose/predicted  │
└───────────┬──────────────┘
            │
            └── 供全局规划器做逼近与抓取判定
```

---

## 快速开始

### 环境要求

| 组件 | 要求 |
|------|------|
| 操作系统 | Ubuntu 22.04 |
| ROS 2 | [Humble](https://docs.ros.org/en/humble/Installation.html)（desktop 安装） |
| Python | 3.10（通过 conda 管理） |
| GPU | NVIDIA + CUDA 12.1（OSTrack 推理需要） |
| 相机 | Azure Kinect DK（[k4a SDK](https://github.com/microsoft/Azure-Kinect-Sensor-SDK) + [ROS 驱动](https://github.com/microsoft/Azure_Kinect_ROS_Driver)） |
| 机械臂 | UR5（Polyscope ≥ 5.9，RTDE 已启用，端口 30004） |
| 夹爪 | Robotiq 2F-140，USB 串口连接 |
| VLM | DashScope / 智谱 / 自部署 vLLM API Key |

### 编译

```bash
# 克隆仓库
git clone --recurse-submodules -b dev \
  http://175.178.46.12:8011/embodied_developer/Magpie.git \
  ~/magpie_ws/src/magpie
cd ~/magpie_ws

# Python 环境
conda create -n magpie python=3.10 -y && conda activate magpie
pip install catkin_pkg empy colcon-common-extensions
pip install torch==2.5.1+cu121 torchvision==0.20.1+cu121 \
  --index-url https://download.pytorch.org/whl/cu121
pip install -r src/magpie/requirements.txt

# ROS 依赖与编译
source /opt/ros/humble/setup.bash
rosdep update && rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --packages-select magpie_interfaces
source install/setup.bash
colcon build --symlink-install
```

详见 [环境配置](docs/setup/environment.md)。

### 配置

```bash
export TONGYI_API_KEY="sk-..."
# 或: export ZHIPU_API_KEY="..."
```

### 启动

```bash
source /opt/ros/humble/setup.bash
source ~/magpie_ws/install/setup.bash
ros2 launch magpie_bringup full_pipeline_ur5.launch.py \
  robot_ip:=192.168.10.174
```

| 启动参数 | 默认值 | 说明 |
|----------|--------|------|
| `robot_ip` | `192.168.10.174` | UR5 控制器 IP |
| `gripper_port` | `/dev/ttyUSB0` | 夹爪串口设备 |
| `speed` | `0.50` | servo 速度 (m/s) |
| `acceleration` | `1.2` | servo 加速度 (m/s²) |
| `timeout_sec` | `30.0` | 启动超时 (s) |

启动后全局规划器自动执行 gohome → IDLE。使用 `ros2 node list` 验证（预期 11 个节点）。

### 发送任务

通过 Topic 直接发送 JSON 任务（VLM 也通过此方式下发）：

```bash
ros2 topic pub /executor/task_json std_msgs/msg/String \
  '{"data": "{\"tasks\": [{\"act\": \"moveTo\", \"target\": \"red_cup\"},
                           {\"act\": \"grip\"},
                           {\"act\": \"release\", \"target\": \"blue_basket\"}]}"}' -1
```

或调用 VLM Service 从自然语言生成任务：

```bash
ros2 service call /vlm/task_command magpie_interfaces/srv/VlmCommand \
  "{command: '把红色杯子放到蓝色篮子里'}"
```

---

## 功能包

| 包 | 说明 | 状态 |
|----|------|------|
| [`magpie_interfaces`](src/magpie_interfaces/README.md) | ROS 2 自定义消息与服务定义 | 稳定 |
| [`magpie_bringup`](src/magpie_bringup/README.md) | Launch 文件与全局参数配置 | 稳定 |
| [`vlm_engine_pkg`](src/vlm_engine_pkg/README.md) | VLM 推理引擎（自然语言 → JSON 任务图） | 稳定 |
| [`tracking_pkg`](src/tracking_pkg/README.md) | OSTrack-256 多目标视觉跟踪 | 稳定 |
| [`object_pose_pkg`](src/object_pose_pkg/) | 单目 RGB-D → 3-DOF 位姿估计 | 稳定 |
| [`kalman_predictor`](src/kalman_predictor/README.md) | 6-DOF CV Kalman 滤波 + 前馈预测 | 稳定 |
| [`global_planner_pkg`](src/global_planner_pkg/) | **核心** — Topic 驱动状态机，抓取释放全流程 | 稳定 |
| [`ur_rtde_control_pkg`](src/ur_rtde_control_pkg/README.md) | UR5 RTDE 笛卡尔控制（servoL/moveL，100Hz） | 稳定 |
| [`gripper_pkg`](src/gripper_pkg/README.md) | Robotiq 2F-140 夹爪串口控制 | 稳定 |
| [`voice_command_pkg`](src/voice_command_pkg/README.md) | 语音指令桥接（ASR 待接入） | 实验 |
| [`foundationpose_pkg`](src/foundationpose_pkg/README.md) | FoundationPose 6-DoF 客户端（ZMQ） | 实验 |

---

## 文档索引

### 入门

| 文档 | 内容 |
|------|------|
| [环境配置](docs/setup/environment.md) | conda 环境、ROS 2 激活、API Key 配置 |
| [硬件参考](docs/setup/hardware.md) | UR5、Robotiq、Kinect 接线与规格 |
| [启动指南](docs/startup/bringup.md) | 全流程启动、逐节点调试 |
| [UR5 操作指南](docs/startup/using_the_ur5.md) | RTDE 配置、控制参数、故障排查 |
| [Piper 操作指南](docs/startup/using_the_piper.md) | Piper 机械臂操作与安全规范 |

### 架构

| 文档 | 内容 |
|------|------|
| [数据链路](docs/architecture/data_pipeline.md) | 端到端数据流（相机 → 机械臂） |
| [技术栈](docs/architecture/tech_stack.md) | 完整技术栈与依赖关系 |
| [控制原理](docs/architecture/arm_control_principles.md) | 笛卡尔/关节空间、速度控制、FK/IK |
| [常见问题](docs/architecture/faq.md) | FAQ 与故障排查 |
| [FoundationPose 服务](docs/architecture/server.md) | 远端 FP 推理服务部署 |

### 设计

| 文档 | 内容 |
|------|------|
| [Global Planner 参数设计](docs/design/global_planner_new_params.md) | 沿轴分解架构与参数说明 |
| [Object Pose 设计](docs/design/object_pose_design.md) | 2D→3D 位姿估计管线 |
| [OSTrack 迁移方案](docs/design/ostrack_migration.md) | CSRT → OSTrack 迁移 |
| [Planner v2 设计](docs/design/new_planner_design.md) | Topic 驱动架构原始设计 |

### 排错与复盘

| 文档 | 内容 |
|------|------|
| [抓取缺陷跟踪](docs/trouble/global_planner_issues_rev2.md) | 当前已知问题跟踪 |
| [相机延迟排查](docs/trouble/camera_latency_debug.md) | DDS + 平滑参数优化 |
| [Z 轴偏差调查](docs/trouble/objpose_z_offset_investigation.md) | 深度测量偏差溯源 |
| [包审计报告](docs/trouble/package_audit_all.md) | 全功能包审计（2026-06-08） |
| [CSRT 跟踪缺陷](docs/trouble/csrt_tracking_issues.md) | CSRT 历史问题分析（已解决） |
| [跟踪延迟分析](docs/trouble/tracking_defect_analysis.md) | Action 嵌套延迟诊断（v2 已解决） |

### 变更日志

详见 [CHANGELOG.md](docs/dev_log/CHANGELOG.md)。历史日志归档于 [`docs/archive/`](docs/archive/)。

---

## 快速排错

| 现象 | 排查 |
|------|------|
| `colcon build` 报 `catkin_pkg` 缺失 | `pip install catkin_pkg empy` |
| 相机仅发布 `/camera/device_status` | `source ~/Azure_Kinect_ROS_Driver/install/setup.bash` |
| 节点互相发现不了 | 检查 `echo $ROS_DOMAIN_ID` 各终端是否一致 |
| VLM 返回 `success=False` | 检查 API Key：`echo $TONGYI_API_KEY` |
| UR5 无响应 | `ping <robot_ip>` 并确认 `/arm_cmd` topic 存在 |
| 抓取偏移或过早触发 | 检查 workspace 凸包：`ros2 topic echo /workspace_boundary` |
| CycloneDDS 未启用 | 确认 `echo $RMW_IMPLEMENTATION` 输出 `rmw_cyclonedds_cpp` |

---
