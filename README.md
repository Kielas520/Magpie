# Magpie (Magpie) 使用教程

> 基于 ROS 2 Humble 的视觉-语言-操作一体化机器人系统。  
> 自然语言指令 → Qwen-VL 视觉理解 → CSRT 跟踪 → 深度投影 3D 位姿 → 卡尔曼预测 → Piper 机械臂抓取。

---

## 目录

1. [环境要求](#1-环境要求)
2. [环境配置（conda）](#2-环境配置conda)
3. [克隆与编译](#3-克隆与编译)
4. [API Key 配置](#4-api-key-配置)
5. [硬件准备](#5-硬件准备)
6. [启动顺序](#6-启动顺序)
7. [卡尔曼预测器（可选但推荐）](#7-卡尔曼预测器可选但推荐)
8. [测试验证](#8-测试验证)
9. [常见问题排查](#9-常见问题排查)
10. [项目架构速览](#10-项目架构速览)

---

## 1. 环境要求

| 项目 | 版本 | 说明 |
|------|------|------|
| **操作系统** | Ubuntu 22.04 | ROS 2 Humble 官方支持 |
| **ROS 2** | Humble | 已充分测试 |
| **Python** | 3.10 | 与 ROS 2 Humble 匹配 |
| **构建工具** | colcon | ROS 2 标准构建 |
| **相机** | Azure Kinect DK | 主相机（深度 + RGB） |

### 安装 ROS 2 Humble（如未安装）

```bash
sudo apt update && sudo apt install curl gnupg lsb-release
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(amd64) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(lsb_release -cs) main" | sudo tee /etc/apt/sources.list.d/ros2.list
sudo apt update
sudo apt install ros-humble-desktop python3-colcon-common-extensions python3-rosdep
sudo rosdep init
rosdep update
```

### 安装 Azure Kinect SDK

```bash
# 安装 libk4a（从微软仓库或 deb）
sudo apt install libk4a1.4 libk4a1.4-dev

# 配置 udev 规则
sudo cp /home/tsingtech/Azure_Kinect_ROS_Driver/scripts/99-k4a.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger
```

---

## 2. 环境配置（conda）

推荐使用独立 conda 环境，避免与系统 Python 冲突。

### 2.1 创建环境

```bash
conda create -n kielas python=3.10 -y
conda activate kielas
```

### 2.2 安装 Python 依赖

```bash
# 编译必需
pip install catkin_pkg empy

# 运行时依赖
pip install -r requirements.txt

# 构建工具
pip install colcon-common-extensions
```

### 2.3 配置 conda 自动加载 ROS 2

让 `kielas` 激活时自动挂载 ROS 2：

```bash
mkdir -p ~/miniconda3/envs/kielas/etc/conda/activate.d
cat > ~/miniconda3/envs/kielas/etc/conda/activate.d/ros2_humble.sh << 'EOF'
#!/bin/bash
source /opt/ros/humble/setup.bash
export PYTHONPATH=/opt/ros/humble/lib/python3.10/site-packages:$PYTHONPATH
export ROS_DOMAIN_ID=211
EOF
```

之后每次 `conda activate kielas` 即自动拥有 ROS 2 环境。

### 2.4 配置 `.bashrc`（可选）

```bash
# ROS 2
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=211

# 工作空间
source ~/synapath_ros_multimodal/synapath_ros_multimodal_control/install/setup.bash

# Azure Kinect 驱动
source /home/tsingtech/Azure_Kinect_ROS_Driver/install/setup.bash
```

---

## 3. 克隆与编译

### 3.1 克隆仓库

```bash
git clone --recurse-submodules -b feature/q5-dual-arm \
  https://gitee.com/oscarwsh/magpie_ros2_humble.git \
  ~/synapath_ros_multimodal/synapath_ros_multimodal_control
```

如果已克隆但子模块为空：

```bash
cd ~/synapath_ros_multimodal/synapath_ros_multimodal_control
git submodule update --init --recursive
```

### 3.2 安装 ROS 依赖

```bash
cd ~/synapath_ros_multimodal/synapath_ros_multimodal_control
rosdep update
rosdep install --from-paths src --ignore-src -r -y
```

### 3.3 编译

```bash
cd ~/synapath_ros_multimodal/synapath_ros_multimodal_control
colcon build --symlink-install
```

`--symlink-install` 使 Python 代码修改后无需重新编译，重启节点即可生效。

如果编译遇到 `magpie_interfaces` 未找到，先单独编译接口包：

```bash
colcon build --packages-select magpie_interfaces
source install/setup.bash
colcon build --symlink-install
```

### 3.4 加载工作空间

```bash
source ~/synapath_ros_multimodal/synapath_ros_multimodal_control/install/setup.bash
```

---

## 4. API Key 配置

Magpie通过云大模型 API 进行视觉理解。

### 4.1 支持的后端

| 后端 | 模型 | 环境变量 | 获取地址 |
|------|------|---------|---------|
| 阿里 DashScope | Qwen-VL 系列 | `TONGYI_API_KEY` | https://dashscope.aliyun.com |
| 智谱 BigModel | GLM-4.5V | `ZHIPU_API_KEY` | https://open.bigmodel.cn |
| 本地 vLLM | 自部署 Qwen3-VL | 无需 Key（改 `config.py` 中的 IP） | - |

### 4.2 配置方式

**方式一：环境变量（推荐）**

```bash
export TONGYI_API_KEY="sk-xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx"
export ZHIPU_API_KEY="xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx.xxxxx"
```

加入 `~/.bashrc` 或 conda activate 脚本持久化。

**方式二：`.env` 文件**

在项目根目录创建 `.env`：

```
TONGYI_API_KEY = "sk-xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx"
ZHIPU_API_KEY = "xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx.xxxxx"
```

### 4.3 切换模型

编辑 `src/vlm_engine_pkg/vlm_engine_pkg/vlm_core/config.py`，修改 `MODEL_CONFIG` 中的模型配置。

---

## 5. 硬件准备

### 5.1 Azure Kinect 相机

1. 连接相机 USB 3.0 接口
2. 验证设备识别：

```bash
lsusb | grep -i kinect
# 应看到: Azure Kinect Depth Camera + Azure Kinect 4K Camera
```

3. 确认设备权限：

```bash
ls -la /dev/bus/usb/002/   # 应有 0666 权限
```

4. 测试相机：

```bash
source /home/tsingtech/Azure_Kinect_ROS_Driver/install/setup.bash
source install/setup.bash
ros2 launch /home/tsingtech/Azure_Kinect_ROS_Driver/launch/driver.launch.py color_format:=bgra
```

正常应看到：
```
Found 1 sensors
K4A Serial Number: 000008613612
STARTING CAMERAS
STARTING IMU
K4A Started
```

话题列表应包含：`/rgb/image_raw`、`/depth/image_raw`、`/points2`、`/imu` 等。

### 5.2 Piper / Q5 机械臂

1. 连接 CAN 总线接口
2. 配置 CAN 接口：

```bash
sudo ip link set can0 type can bitrate 1000000
sudo ip link set up can0
```

3. 验证连通：

```bash
candump can0   # 应看到 CAN 帧输出
```

### 5.3 夹爪（串口）

如使用 ChangingTek 串口夹爪：

```bash
ls /dev/ttyUSB*   # 确认设备存在
sudo usermod -aG dialout $USER   # 添加串口权限（需重新登录）
```

---

## 6. 启动顺序

完整管线按以下顺序启动（每个步骤一个终端）。

### 终端 1：Azure Kinect 相机 (启动管线)

推荐使用一键启动脚本，自动拉起所有节点：

```bash
conda activate kielas
source /home/tsingtech/Azure_Kinect_ROS_Driver/install/setup.bash
source ~/synapath_ros_multimodal/synapath_ros_multimodal_control/install/setup.bash

ros2 launch object_pose_pkg full_pipeline.launch.py
```

这将启动：
1. Azure Kinect 驱动（图像 remap → `/camera/color`、`/camera/depth`）
2. VLM 推理引擎（`/vlm/task_command` 服务）
3. CSRT 视觉追踪（`/tracking/result` 话题）
4. 3D 位姿估计（`/object_pose/target` 话题）
5. 动作执行器（`/action_executor/execute` Action）
6. Piper 机械臂控制（`/execute_pose` Action + `/gripper` 话题）

### 也可分步启动（调试用）

```bash
# 终端 2：VLM 推理
ros2 run vlm_engine_pkg vlm_engine

# 终端 3：视觉追踪
ros2 run tracking_pkg local_tracking_node

# 终端 4：3D 位姿估计
ros2 run object_pose_pkg object_pose_node

# 终端 5：Piper 机械臂控制
ros2 run piper_control_pkg piper_control_node \
  --ros-args -p auto_enable:=true -p move_speed_rate:=20

# 终端 6：动作执行器
ros2 run action_executor_pkg action_executor_node
```

### 仅感知管线（无机械臂）

如需仅测试感知部分，使用 `kinect_system.launch.py`：

```bash
ros2 launch object_pose_pkg kinect_system.launch.py
```

该 launch 包含：Azure Kinect + 位姿估计 + VLM + 追踪（不含 action_executor 和 piper_control）。

### 发送测试指令

```bash
ros2 service call /vlm/task_command magpie_interfaces/srv/VlmCommand \
  "{command: '请找到画面中的纸巾盒和篮子，把纸巾盒放在篮子上'}"
```

VLM 返回 JSON 格式：

```json
{
  "say": "好的，我看到了红色杯子",
  "task": "抓取红色杯子",
  "acts": [["moveTo", "red_cup"], ["grip", "red_cup"], ["release"]],
  "objs": {"red_cup": [248, 497, 383, 912]}
}
```

---

## 7. 卡尔曼预测器（可选但推荐）

卡尔曼预测器在 `kalman_predictor` 包中，提供两套滤波器实现，订阅 `/object_pose/target`，发布 `/object_pose/predicted`。

### 7.1 滤波器选择

| 文件 | 状态维数 | 核心 | 适用场景 |
|------|---------|------|---------|
| `kalman6D.py` | 12 维 EKF（位置+速度+欧拉角+角速度） | Numba JIT 加速 | **默认推荐**，含旋转跟踪 |
| `kalman3D.py` | 6 维 CV（位置+速度） | 纯 NumPy | 简单场景，仅需平移跟踪 |

### 7.2 启动

```bash
# 从 YAML 加载参数（推荐）
ros2 launch kalman_predictor kalman_predictor.launch.py

# 或直接运行
ros2 run kalman_predictor kalman_predictor_node
```

### 7.3 预测模式

| 模式 | 含义 | 适用场景 |
|------|------|----------|
| `none` | 不预测，仅滤波平滑 | 静止物体 |
| `manual` | 固定提前量 = `manual_predict_time` 秒 | 已知固定系统延迟 |
| `auto` | 提前量 = 两次 predict 之间的实际 dt | 延迟来自消息到达间隔 |
| `hybrid` | 提前量 = `manual_predict_time` + `system_delay` | **推荐默认** |

### 7.4 核心参数

所有参数支持 `rqt_reconfigure` 或 `ros2 param set` 热更新。

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `predict_mode` | `hybrid` | 预测模式 |
| `manual_predict_time` | 0.1 | 手动前馈时间 (s) |
| `lost_timeout_sec` | 0.5 | 物体丢失超时 (s) |
| `publish_rate` | 30.0 | 发布频率 (Hz) |
| `q_pos_xy` | 0.001 | XY 位置过程噪声 |
| `q_pos_z` | 0.001 | Z 位置过程噪声 |
| `q_vel_xy` | 0.1 | XY 速度过程噪声 |
| `r_xy` | 0.005 | XY 观测噪声 |
| `r_z` | 0.015 | Z 观测噪声（深度易跳变） |
| `max_jump_dist` | 0.15 | 跳变阻断阈值 (m) |
| `q_rot` | 0.01 | 角度过程噪声 |
| `r_rot` | 0.01 | 角度观测噪声 |

### 7.5 状态机

```
DETECTING (帧数 < 10)
  速度未收敛，输出纯平滑位姿，不叠加预测提前量
  ↓（超过 10 帧）
TRACKING (帧数 >= 10, 正常收到观测)
  速度已收敛，按 predict_mode 输出前馈预测位姿
  ↓（丢失观测）
TMP_LOST (帧数 >= 10, 暂时丢帧)
  用最后已知速度 + 匀速模型外推
  ↓（超时 lost_timeout_sec）
REMOVED → 删除滤波器
```

### 7.6 接入管线

kalman_predictor 插入在 object_pose_pkg 和 action_executor_pkg 之间：

```
/object_pose/target → kalman_predictor_node → /object_pose/predicted → action_executor
```

启动后 action_executor 自动使用 `/object_pose/predicted`，无需额外配置。如未启动预测器，action_executor 会回退到使用 `/object_pose/target`。

---

## 8. 测试验证

### 8.1 检查节点是否都在运行

```bash
ros2 node list
# 应包含: k4a_ros_device_node, vlm_robot_node, tracking_node,
#         object_pose_node, kalman_predictor_node, action_executor_node, piper_control_node
```

### 8.2 查看话题数据

```bash
# 相机图像频率
ros2 topic hz /camera/color/image_raw

# 追踪结果
ros2 topic echo /tracking/result

# 物体位姿
ros2 topic echo /object_pose/target

# 卡尔曼预测位姿
ros2 topic echo /object_pose/predicted

# 所有话题
ros2 topic list
```

### 8.3 RViz 可视化

```bash
rviz2 -d ~/synapath_ros_multimodal/synapath_ros_multimodal_control/src/rviz.rviz
```

可观察：TF 树、物体位姿 Marker、卡尔曼预测绿色球体 Marker。

### 8.4 查看 TF 树

```bash
ros2 run tf2_tools view_frames
# 生成 frames.pdf
```

### 8.5 仿真模式（无真机）

如无真实机械臂，用仿真节点替代：

```bash
ros2 run piper_control_pkg sim_piper_node
```

`sim_piper_node` 接收 `/execute_pose` Action，打印日志但不控制电机。

---

## 9. 常见问题排查

### 9.1 编译问题

**colcon build 报 `ModuleNotFoundError: No module named 'catkin_pkg'`**

```bash
pip install catkin_pkg empy
```

**orbbec_camera 编译报 `cannot find -lOrbbecSDK: No such file or directory`**

OrbbecSDK 捆绑库中缺少链接器所需的 `libOrbbecSDK.so` 符号链接：

```bash
cd src/camera_driver_pkg/OrbbecSDK_ROS2/orbbec_camera/SDK/lib/x64
ln -sf libOrbbecSDK.so.2 libOrbbecSDK.so
```

然后重新编译：
```bash
colcon build --packages-select orbbec_camera
```

**子模块未初始化**

```bash
git submodule update --init --recursive
```

### 9.2 相机问题

**目标话题列表仅见 `/camera/device_status` 而非 `/camera/color/image_raw` 等**

说明未正确启动 Azure Kinect 驱动。执行：

```bash
source /home/tsingtech/Azure_Kinect_ROS_Driver/install/setup.bash
```

然后重启动画线。

**节点启动显示 `FAILED to poll cameras`**

检查：
1. Kinect 是否已连接 USB 3.0（`lsusb | grep Kinect`）
2. 设备权限（`ls -la /dev/bus/usb/002/` 应为 `crw-rw-rw-`）
3. 重新插拔 USB

**启动后话题列表与预期不符**

使用 `full_pipeline.launch.py` 时，Kinect remap 后的话题为：
- `/camera/color/image_raw`（原 `/rgb/image_raw`）
- `/camera/color/camera_info`
- `/camera/depth/image_raw`（原 `/depth_to_rgb/image_raw`）
- `/camera/depth/camera_info`

使用 `driver.launch.py` 直连时，话题名为原始名称（`/rgb/`、`/depth/` 等）。

### 9.3 运行时问题

**`ros2 run` 报 `Package 'xxx' not found`**

```bash
source ~/synapath_ros_multimodal/synapath_ros_multimodal_control/install/setup.bash
```

**节点找不到话题**

检查 `ROS_DOMAIN_ID` 是否一致：

```bash
echo $ROS_DOMAIN_ID   # 所有终端应为 211
```

**VLM 返回 `success=False`**

1. 检查 `echo $TONGYI_API_KEY` 是否正确设置
2. 检查网络是否能访问 API
3. 检查 `config.py` 中的模型名称是否有效

### 9.4 机械臂问题

**Piper 机械臂不移动**

```bash
# 1. 检查 CAN 接口
ifconfig can0   # 应显示 UP,RUNNING

# 2. 检查 Action 服务
ros2 action list | grep execute_pose

# 3. 查看日志
ros2 run rqt_console rqt_console
```

**夹爪无法打开（串口）**

```bash
ls /dev/ttyUSB*
sudo usermod -aG dialout $USER   # 然后重新登录
```

---

## 10. 项目架构速览

### 10.1 核心数据流

```
Azure Kinect
  ├── /camera/color/image_raw ──→ VLM 引擎, CSRT 追踪
  └── /camera/depth/image_raw ──→ 3D 位姿估计

VLM 引擎 (AI 大脑)
  ← 用户指令 (/vlm/task_command Service)
  → 启动追踪 (/tracking/start Service)
  → 启动任务 (/action_executor/execute Action)

CSRT 追踪
  → /tracking/result ──→ object_pose_pkg

3D 位姿估计
  → /object_pose/target ──→ kalman_predictor (可选)
                               │
                     ┌─────────┴─────────┐
                     ▼                    ▼
            /object_pose/predicted   action_executor (fallback)
                     │
                     ▼
            action_executor_pkg
              ├─→ /execute_pose Action ──→ Piper 机械臂
              └─→ /gripper Bool       ──→ 夹爪
```

### 10.2 包列表

| 包 | 状态 | 用途 |
|----|------|------|
| `magpie_interfaces` | 稳定 | 公共 ROS 2 接口定义 |
| `vlm_engine_pkg` | 可用 | VLM 推理，自然语言 → JSON |
| `tracking_pkg` | 可用 | CSRT 视觉追踪（本地/远程） |
| `object_pose_pkg` | 可用 | 2D bbox + 深度 → 3D 位姿，低通滤波 |
| `kalman_predictor` | 可用 | 6D/12D 卡尔曼滤波 + 前馈预测，Numba 加速 |
| `action_executor_pkg` | 可用 | JSON → 机械臂动作序列 |
| `piper_control_pkg` | 可用 | Piper/Q5 CAN 控制（含仿真） |
| `gripper_pkg` | 可用 | ChangingTek 串口夹爪 |
| `foundationpose_pkg` | 待完善 | 6-DoF FoundationPose 位姿估计（ZMQ） |
| `ruckig_pkg` | 可用（旧） | UR Ruckig 轨迹生成（已迁移至 Piper） |
| `moveit_ur_pkg` | 不可用 | 旧 UR MoveIt 方案 |
| `voice_command_pkg` | 占位 | ASR 语音输入（未实现） |
| `isaac_sim_adapter_pkg` | 独立模块 | Isaac Sim 仿真桥接 |
| `camera_driver_pkg` | 可用 | Orbbec Gemini 相机驱动（OrbbecSDK v2.7.2） |

### 10.3 关键接口

**服务：**

| 服务 | 类型 | 说明 |
|------|------|------|
| `/vlm/task_command` | `VlmCommand` | 发送自然语言指令 |
| `/tracking/start` | `StartTracking` | 启动多对象 CSRT 追踪 |
| `/tracking/stop` | `StopTracking` | 停止追踪 |
| `/go_home` | `Trigger` | 机械臂回零 |

**Action：**

| Action | 类型 | 说明 |
|--------|------|------|
| `/action_executor/execute` | `ExecuteTaskSequence` | 接收 VLM JSON，执行任务序列 |
| `/execute_pose` | `ExecutePose` | 末端位姿控制（Piper 提供） |

**话题：**

| 话题 | 类型 | 说明 |
|------|------|------|
| `/camera/color/image_raw` | Image | 彩色图像 |
| `/camera/depth/image_raw` | Image | 深度图像 |
| `/tracking/result` | TrackingResult | 跟踪 bbox |
| `/object_pose/target` | ObjectPoseArray | 物体 3D 位姿（原始） |
| `/object_pose/predicted` | ObjectPoseArray | 卡尔曼预测位姿 |
| `/gripper` | Bool | 夹爪控制 |
| `/preset_pose` | String | 预设位姿指令 |

---

*最后更新：2026-05-28*
