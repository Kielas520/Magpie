# Magpie — VLM 驱动的机器人操作系统

> ROS 2 Humble | UR5 | Robotiq 2F-140 | Azure Kinect DK | FoundationPose 6D

## 项目概述

Magpie 是一个端到端的机器人操作系统。用户输入自然语言指令（如"把纸箱子拿起来放到篮子里"），系统通过 VLM 多模态大模型理解意图，FoundationPose 6-DoF + Cutie 2D 跟踪锁定目标，Kalman 15 态 EKF 融合位姿，最终驱动 UR5 机械臂完成多步骤抓取-放置任务。

系统运行在单台 Ubuntu 22.04 工作站上。感知由 Azure Kinect DK 提供同步 RGB-D，决策层由 `global_planner_pkg` 通过纯 Topic 驱动状态机实现，机械臂通过 RTDE（500Hz servoL/moveL）直连控制，无需 MoveIt 和 `ur_robot_driver`。

---

## 快速开始

### 1. 启动系统

```bash
conda activate magpie
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch magpie_bringup full_pipeline_ur5.launch.py
```

启动后等待约 10 秒，日志出现 `[global_planner_node]: GOHOME → IDLE` 表示系统就绪。

| 启动参数 | 默认值 | 说明 |
|----------|--------|------|
| `robot_ip` | `192.168.10.174` | UR5 控制器 IP |
| `gripper_port` | `/dev/ttyUSB0` | 夹爪串口 |
| `speed` | `0.50` | servo 速度 (m/s) |
| `acceleration` | `1.2` | servo 加速度 (m/s²) |
| `timeout_sec` | `30.0` | 启动超时 (s) |

### 2. 发送自然语言指令

```bash
ros2 service call /vlm/task_command magpie_interfaces/srv/VlmCommand \
  "{command: '把纸箱子拿起来'}"
```

**指令无需指定对象名或坐标**，VLM 自动识别场景中的物体并生成动作序列。例如：

```bash
# 简单抓取
ros2 service call /vlm/task_command magpie_interfaces/srv/VlmCommand \
  "{command: '把辣椒拿起来然后放下'}"

# 多物体操作
ros2 service call /vlm/task_command magpie_interfaces/srv/VlmCommand \
  "{command: '把辣椒和纸箱子放到篮子里然后放下'}"
```

### 3. 预期流程

```
发送指令 → VLM 推理（1-2s） → FoundationPose 初始化（10-50s）
→ Kalman 预热（1.5s） → 机械臂跟踪悬停（3-5s）
→ 下探抓取 → 抬升 → 移动到目标 → 释放 → 回原点
```

每个状态转换都会打印到终端（`IDLE → MOVING → GRIPPING → RELEASING → GOHOME`）。

---

## 系统架构

```
用户指令 (自然语言)
  │  ros2 service call /vlm/task_command
  ▼
VlmRobotNode                              global_planner_node
  1. 拍照 → VLM API → JSON 任务图            状态机: GOHOME → IDLE
  2. 发起 FP 初始化 (异步)                      → MOVING → GRIPPING
  │                                            → RELEASING
  │  /executor/task_json (Topic)                │
  │                                            ▼
  ▼                                       /arm_cmd → UR5 RTDE
FoundationPoseCoordinator                /gripper → Robotiq 2F-140
  SAM-HQ → Hunyuan3D mesh → FP register
  → Cutie 30Hz mask + FP 5Hz async 6D
  │  /object_pose/target, /object_pose/cutie_pos
  ▼
Kalman6D (15D EKF 双源融合)
  → /object_pose/predicted (base_link)
```

详细架构见 [docs/architecture/full_stack.md](docs/architecture/full_stack.md)。

---

## VLM 任务协议

VLM 返回的 JSON 格式：

```json
{
  "say": "目标物体为纸箱子",
  "task": "抓取纸箱子",
  "acts": [
    ["moveTo", "cardboard_box"],
    ["grip", "cardboard_box"],
    ["release"]
  ],
  "objs": {
    "cardboard_box": [581, 362, 638, 496]
  }
}
```

支持的动作类型：`moveTo`（跟踪）、`grip`（抓取）、`release`（释放）、`moveOut`（移走，跳过）。

---

## 全局规划器配置

核心参数位于 `src/global_planner_pkg/config/global_planner.yaml`：

```yaml
# 双轴架构
gripper_axis: 0              # 夹爪朝向轴 (0=X, 1=Y, 2=Z)
approach_axis_idx: 2         # 下探轴 (0/1/2, 必须≠ gripper_axis)

# 抓取
hover_height: 0.28           # bbox 表面上方悬停高度 (m)
ee_obj_grip_dist_tol: [0.170, 0.240]  # 下探触发距离 (m)
gripper_width: 0.14          # 夹爪最大开口 (m)

# 预热
kalman_warmup_frames: 10     # 已不再使用，实际用 1.5s 时间等待

# 可视化
debug_target_pose: true      # RViz 显示 TCP 目标位姿
```

---

## 功能包索引

| 包 | 说明 |
|----|------|
| [foundationpose_pkg](src/foundationpose_pkg/README.md) | **v3 主流程** FP 6-DoF 管线（Coordinator + Cutie + SAM-HQ + Hunyuan3D） |
| [kalman_predictor](src/kalman_predictor/README.md) | Kalman6D 15 态双源 EKF 融合 |
| [global_planner_pkg](src/global_planner_pkg/) | **核心** Topic 驱动状态机（双轴 6D 抓取） |
| [ur_rtde_control_pkg](src/ur_rtde_control_pkg/README.md) | UR5 RTDE（servoL/moveL/servoJ，500Hz） |
| [gripper_pkg](src/gripper_pkg/README.md) | Robotiq 2F-140 夹爪 |
| [vlm_engine_pkg](src/vlm_engine_pkg/README.md) | VLM 推理引擎 |
| [magpie_interfaces](src/magpie_interfaces/README.md) | ROS 2 自定义消息/服务 |
| [magpie_bringup](src/magpie_bringup/README.md) | Launch 文件与参数配置 |
| [tracking_pkg](src/tracking_pkg/README.md) | [v2 回退] OSTrack-256 |
| [object_pose_pkg](src/object_pose_pkg/) | [v2 回退] 2D→3D 位姿 |

---

## 文档索引

| 文档 | 内容 |
|------|------|
| [启动指南](docs/startup/bringup.md) | FoundationPose 6D 启动流程 |
| [端到端 Checklist](docs/startup/e2e_checklist.md) | 全链路验证清单 |
| [全栈架构](docs/architecture/full_stack.md) | 完整技术栈与架构版本 |
| [数据链路](docs/architecture/data_pipeline.md) | v2/v3 端到端数据流 |
| [Global Planner 双轴架构](docs/design/global_planner_dual_axis_refactor.md) | **最新** 双轴参数架构 |
| [变更日志](docs/dev_log/CHANGELOG.md) | 完整变更记录 |

归档文档见 [`docs/archive/`](docs/archive/)。

---

## 环境配置

- Ubuntu 22.04 + ROS 2 Humble
- conda 环境 `magpie`（Python 3.10）
- Azure Kinect DK + k4a SDK + ROS 驱动
- UR5 Polyscope >= 5.9，RTDE 已启用
- VLM API Key（DashScope/智谱/本地 vLLM）

详细见 [环境配置](docs/setup/environment.md) 和 [硬件接线](docs/setup/hardware.md)。

```bash
# 克隆与编译
git clone --recurse-submodules -b dev \
  http://175.178.46.12:8011/embodied_developer/Magpie.git \
  ~/magpie_ws/src/magpie
cd ~/magpie_ws
conda create -n magpie python=3.10 -y && conda activate magpie
pip install -r src/magpie/requirements.txt
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
```

**API Key 配置**：
```bash
export TONGYI_API_KEY="sk-xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx"
```

---

## 快速排错

```bash
# 相机无数据 — 驱动未 source
source ~/Azure_Kinect_ROS_Driver/install/setup.bash

# VLM 返回失败 — API Key 缺失
echo $TONGYI_API_KEY

# UR5 无响应
ping <robot_ip>
ros2 topic list | grep arm_cmd

# 查看系统状态
ros2 topic echo /executor/state

# RViz 可视化
ros2 run rviz2 rviz2
# 添加 /object_pose/predicted_markers (物体系 BBox)
# 添加 /global_planner/target_pose_marker (TCP 目标)
# 添加 /workspace_markers (工作空间边界)

# colcon build 失败
pip install catkin_pkg empy

# 夹爪未连接
ls /dev/ttyUSB0 && sudo chmod 666 /dev/ttyUSB0
```
