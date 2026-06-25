# Magpie — VLM 驱动的机器人操作系统

> ROS 2 Humble | UR5 | Robotiq 2F-140 | Azure Kinect DK

## 项目概述

Magpie 是一个端到端的机器人操作系统。用户输入自然语言指令（如"把红色杯子放到蓝色篮子里"），系统通过 VLM 多模态大模型理解意图，OSTrack 视觉跟踪锁定目标，深度投影恢复 3D 位姿，最终驱动 UR5 机械臂完成抓取任务。

系统运行在单台 Ubuntu 22.04 工作站上。感知由 Azure Kinect DK 提供同步 RGB-D，决策层由 `global_planner_pkg` 通过纯 Topic 驱动状态机实现，机械臂通过 RTDE（500Hz servoL/moveL）直连控制，无需 MoveIt 和 `ur_robot_driver`。内置 6 维 CV Kalman 预测器补偿感知到执行的延迟，ConvexHull 工作空间约束保障安全。

支持多目标动态跟踪重规划、Robotiq 2F-140 夹爪控制、语音指令入口（ASR 开发中）、FoundationPose 6-DoF 位姿估计（实验性）。

## 快速开始

### 环境要求

- Ubuntu 22.04
- [ROS 2 Humble](https://docs.ros.org/en/humble/Installation.html)（desktop 安装）
- conda（Miniconda 或 Anaconda）
- Azure Kinect DK + [k4a SDK](https://github.com/microsoft/Azure-Kinect-Sensor-SDK) + [ROS 驱动](https://github.com/microsoft/Azure_Kinect_ROS_Driver)
- UR5（Polyscope >= 5.9，RTDE 已启用，端口 30004）
- VLM API Key（DashScope/智谱/自部署 vLLM）

### 克隆与编译

```bash
git clone --recurse-submodules -b dev \
  http://175.178.46.12:8011/embodied_developer/Magpie.git \
  ~/magpie_ws/src/magpie
cd ~/magpie_ws

pip install torch==2.5.1+cu121 torchvision==0.20.1+cu121 \
  --index-url https://download.pytorch.org/whl/cu121

conda create -n magpie python=3.10 -y && conda activate magpie
pip install catkin_pkg empy colcon-common-extensions
pip install -r src/magpie/requirements.txt

source /opt/ros/humble/setup.bash
rosdep update && rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --packages-select magpie_interfaces
source install/setup.bash
colcon build --symlink-install
```

### 配置 API Key

```bash
export TONGYI_API_KEY="sk-xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx"
# 或: export ZHIPU_API_KEY="xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx.xxxxx"
```

详细环境配置见 [环境配置](docs/setup/environment.md)。

### 启动全流程

```bash
source /opt/ros/humble/setup.bash
source ~/magpie_ws/install/setup.bash
ros2 launch magpie_bringup full_pipeline_ur5.launch.py robot_ip:=192.168.10.174
```

| 启动参数 | 默认值 | 说明 |
|----------|--------|------|
| `robot_ip` | `192.168.10.174` | UR5 控制器 IP |
| `gripper_port` | `/dev/ttyUSB0` | 夹爪串口 |
| `speed` | `0.50` | servo 速度 (m/s) |
| `acceleration` | `1.2` | servo 加速度 (m/s²) |
| `timeout_sec` | `30.0` | 启动超时 (s) |

预期：`global_planner_node` 自动 gohome → IDLE，`ur_rtde_controller_node` 连接 UR5 并发布 TF。用 `ros2 node list` 验证，应看到 11 个节点。

发送任务指令：

```bash
ros2 topic pub /executor/task_json std_msgs/msg/String \
  '{"data": "{\"tasks\": [{\"act\": \"moveTo\", \"target\": \"红色杯子\"}, {\"act\": \"grip\"}, {\"act\": \"release\", \"target\": \"蓝色篮子\"}]}"}' -1
```

## 功能包索引

| 包 | 说明 |
|----|------|
| [magpie_interfaces](src/magpie_interfaces/README.md) | ROS 2 自定义消息、服务定义 |
| [magpie_bringup](src/magpie_bringup/README.md) | 全流程 launch 文件与参数配置 |
| [vlm_engine_pkg](src/vlm_engine_pkg/README.md) | VLM 推理引擎（自然语言 → JSON 任务图） |
| [tracking_pkg](src/tracking_pkg/README.md) | OSTrack-256 多目标视觉跟踪 |
| [object_pose_pkg](src/object_pose_pkg/) | 2D bbox + 深度 → base_link 下 3D 位姿 |
| [kalman_predictor](src/kalman_predictor/README.md) | 6 维 CV Kalman 滤波 + 前馈预测 |
| [global_planner_pkg](src/global_planner_pkg/) | 核心，Topic 驱动状态机（抓取/释放全流程） |
| [ur_rtde_control_pkg](src/ur_rtde_control_pkg/README.md) | UR5 RTDE 笛卡尔控制（servoL/moveL，100Hz） |
| [gripper_pkg](src/gripper_pkg/README.md) | Robotiq 2F-140 夹爪串口控制 |
| [voice_command_pkg](src/voice_command_pkg/README.md) | 语音指令桥接（ASR 待接入） |
| [foundationpose_pkg](src/foundationpose_pkg/README.md) | FoundationPose 6-DoF 客户端（实验性，未接入主流程） |

## 文档索引

### 环境配置

| 文档 | 内容 |
|------|------|
| [环境配置](docs/setup/environment.md) | conda 环境、ROS 2 激活、API Key |
| [硬件](docs/setup/hardware.md) | UR5、Robotiq、Kinect 接线与参数 |

### 项目架构

| 文档 | 内容 |
|------|------|
| [数据链路](docs/architecture/data_pipeline.md) | 端到端数据流（相机→机械臂） |
| [技术栈](docs/architecture/tech_stack.md) | 完整技术栈与依赖 |
| [控制原理](docs/architecture/arm_control_principles.md) | 笛卡尔/关节空间、速度控制 |
| [常见问题](docs/architecture/faq.md) | 故障排查 FAQ |
| [FoundationPose 服务](docs/architecture/server.md) | 远端 FP 推理服务部署 |

### 设计文档

| 文档 | 内容 |
|------|------|
| [Global Planner 参数设计](docs/design/global_planner_new_params.md) | 沿轴分解架构 + 参数说明 |
| [Object Pose 设计](docs/design/object_pose_design.md) | 2D→3D 位姿估算管线 |
| [OSTrack 迁移](docs/design/ostrack_migration.md) | CSRT → OSTrack 迁移方案 |
| [新 Planner 设计](docs/design/new_planner_design.md) | v2 Topic 驱动架构原始设计 |


### 操作与排错

| 文档 | 内容 |
|------|------|
| [启动指南](docs/startup/bringup.md) | 启动流程、参数、逐节点调试 |
| [UR5 操作指南](docs/startup/using_the_ur5.md) | RTDE 配置、控制参数、故障排查 |
| [Piper 操作指南](docs/startup/using_the_piper.md) | Piper 机械臂实操与安全规范 |
| [变更日志](docs/dev_log/CHANGELOG.md) | 完整变更记录 |

### 问题复盘

| 文档 | 内容 |
|------|------|
| [下探与抓取缺陷](docs/trouble/global_planner_issues_rev2.md) | 当前已知问题跟踪 |
| [相机延迟排查](docs/trouble/camera_latency_debug.md) | DDS + 平滑参数优化 |
| [Z 轴偏差调查](docs/trouble/objpose_z_offset_investigation.md) | 深度测量偏差溯源 |
| [包审计](docs/trouble/package_audit_all.md) | 全功能包审计（2026-06-08） |

归档文档见 [`docs/archive/`](docs/archive/)。

## 快速排错

```bash
# colcon build 失败: catkin_pkg 未安装
pip install catkin_pkg empy

# 相机只发 /camera/device_status — 驱动未 source
source ~/Azure_Kinect_ROS_Driver/install/setup.bash

# 节点互相发现不了 — domain ID 不一致
echo $ROS_DOMAIN_ID   # 所有终端应统一

# VLM 返回 success=False — API Key 缺失或过期
echo $TONGYI_API_KEY

# UR5 无响应 — 检查网络和 Topic
ping <robot_ip>
ros2 topic list | grep arm_cmd

# 抓取异常 — 检查工作空间凸包
ros2 topic echo /workspace_boundary
```
