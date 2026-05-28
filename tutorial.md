# 百舸 (Baige) 开发教程

> 基于 ROS 2 Humble 的多模态机械臂操控系统。用户说自然语言 → AI 视觉理解 → 机械臂抓取物体。

---

## 目录

1. [环境要求](#1-环境要求)
2. [环境配置](#2-环境配置)
3. [克隆与编译](#3-克隆与编译)
4. [API Key 配置](#4-api-key-配置)
5. [硬件准备](#5-硬件准备)
6. [启动顺序](#6-启动顺序)
7. [测试验证](#7-测试验证)
8. [常见问题排查](#8-常见问题排查)
9. [项目架构速览](#9-项目架构速览)

---

## 1. 环境要求

| 项目 | 最低版本 | 说明 |
|------|---------|------|
| **操作系统** | Ubuntu 22.04 | 推荐，ROS 2 Humble 官方支持 |
| **ROS 2** | Humble / Jazzy | 推荐 Humble（已充分测试） |
| **Python** | 3.10+ | 系统自带即可 |
| **构建工具** | colcon | ROS 2 标准构建工具 |
| **rosdep** | 最新 | 依赖自动安装 |
| **Git** | 2.0+ | 含子模块克隆 |

### 安装 ROS 2 Humble（如未安装）

```bash
# 添加 ROS 2 apt 源
sudo apt update && sudo apt install curl gnupg lsb-release
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(lsb_release -cs) main" | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null

# 安装 ROS 2 Humble 桌面版
sudo apt update
sudo apt install ros-humble-desktop python3-colcon-common-extensions python3-rosdep

# 初始化 rosdep
sudo rosdep init
rosdep update
```

### 安装额外 Python 依赖

```bash
pip install --user tiktoken python-dotenv openai "numpy<2" rich Pillow looptick pyzmq minimalmodbus scipy
```

> 或使用项目根目录的 `requirements.txt`：
> ```bash
> pip install --user -r requirements.txt
> ```
> 注意：`requirements.txt` 仅含核心依赖，`rich`, `Pillow`, `looptick`, `pyzmq`, `minimalmodbus`, `scipy` 需手动安装。

---

## 2. 环境配置

### 2.1 创建工作空间

```bash
mkdir -p ~/baige_ws/src
```

### 2.2 配置环境变量（可选）

在 `~/.bashrc` 末尾加入：

```bash
# ROS 2
source /opt/ros/humble/setup.bash

# 百舸工作空间（编译后生效）
source ~/baige_ws/install/setup.bash

# ROS Domain ID（避免多机干扰，默认 211）
export ROS_DOMAIN_ID=211
```

然后执行 `source ~/.bashrc` 或打开新终端。

---

## 3. 克隆与编译

### 3.1 克隆仓库（含子模块）

```bash
cd ~/baige_ws
git clone --recurse-submodules -b feature/q5-dual-arm --single-branch \
  https://gitee.com/oscarwsh/baige_ros2_humble.git src
```

> **重要**：必须使用 `--recurse-submodules`，否则 `camera_driver_pkg/OrbbecSDK_ROS2` 子模块为空，编译会失败。

### 3.2 安装 ROS 依赖

```bash
cd ~/baige_ws
rosdep update
rosdep install --from-paths src --ignore-src -r -y
```

### 3.3 编译

```bash
cd ~/baige_ws
colcon build --symlink-install
```

> `--symlink-install`：Python 代码修改后无需重新编译，直接重启节点即可生效。

### 3.4 加载工作空间

```bash
source ~/baige_ws/install/setup.bash
```

> 每次新终端需执行，或加入 `~/.bashrc`。

### 3.5 快捷初始化脚本

项目提供 `scripts/init_baige_ws.sh`：

```bash
source ~/baige_ws/src/scripts/init_baige_ws.sh
```

等价于：
```bash
cd ~/baige_ws && source ./install/setup.bash && export ROS_DOMAIN_ID=211
```

---

## 4. API Key 配置

百舸通过云大模型 API 进行视觉理解，需配置 API Key。

### 4.1 支持的后端

| 后端 | 模型 | 需配置的环境变量 | 获取地址 |
|------|------|-----------------|---------|
| 阿里 DashScope | Qwen-VL 系列 | `TONGYI_API_KEY` | https://dashscope.aliyun.com |
| 智谱 BigModel | GLM-4.5V | `ZHIPU_API_KEY` | https://open.bigmodel.cn |
| 本地 vLLM | 自部署 | 无需 Key，改 `config.py` 中的 IP | - |

### 4.2 配置方式

**方式一：环境变量（推荐）**

在 `~/.bashrc` 中添加：

```bash
export TONGYI_API_KEY="sk-xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx"
export ZHIPU_API_KEY="xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx.xxxxx"
```

**方式二：`.env` 文件**

在项目根目录创建 `.env`：

```
TONGYI_API_KEY = "sk-xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx"
ZHIPU_API_KEY = "xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx.xxxxx"
```

### 4.3 切换模型

编辑 `src/vlm_engine_pkg/vlm_engine_pkg/vlm_core/config.py`，修改 `MODEL_CONFIG` 中的目标模型配置。

---

## 5. 硬件准备

### 5.1 相机（Orbbec Gemini 2）

配置 udev 规则：

```bash
cd ~/baige_ws/src/camera_driver_pkg/OrbbecSDK_ROS2/orbbec_camera/scripts
sudo bash install_udev_rules.sh
sudo udevadm control --reload-rules && sudo udevadm trigger
```

连接相机后，重新插拔 USB。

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

### 5.3 UR 机械臂

1. 确认机械臂 IP 地址（默认 `192.168.58.100`）
2. 用 `ping 192.168.58.100` 验证网络连通
3. CB3 控制器需加载外部控制接口程序（URCap）

---

## 6. 启动顺序

百舸支持两种机械臂方案：**Piper/Q5（CAN 总线）** 和 **UR（Ethernet + Ruckig）**。以下分别说明。

### 6.1 场景 A：Piper / Q5 真机（推荐的主链路）

```
终端 1 ---- 相机驱动
终端 2 ---- 机械臂驱动
终端 3 ---- VLM 推理
终端 4 ---- 视觉追踪
终端 5 ---- 3D 位姿估计
终端 6 ---- 卡尔曼预测（可选）
终端 7 ---- 动作执行
终端 8 ---- 发送指令
```

#### 第一步：启动相机

```bash
source ~/baige_ws/install/setup.bash && export ROS_DOMAIN_ID=211
ros2 launch orbbec_camera gemini2.launch.py
```

验证：
```bash
ros2 topic hz /camera/color/image_raw
# 应显示 ~30Hz
```

#### 第二步：启动机械臂驱动

```bash
source ~/baige_ws/install/setup.bash && export ROS_DOMAIN_ID=211
ros2 run piper_control_pkg piper_control_node
```

#### 第三步：启动 VLM 推理引擎

```bash
source ~/baige_ws/install/setup.bash && export ROS_DOMAIN_ID=211
ros2 run vlm_engine_pkg vlm_engine
```

预期日志：
```
[INFO] [xxxx] [vlm_robot_node]: VLM Robot Node 已启动，等待指令...
```

#### 第四步：启动视觉追踪

```bash
source ~/baige_ws/install/setup.bash && export ROS_DOMAIN_ID=211
ros2 run tracking_pkg local_tracking_node
```

预期日志：
```
[INFO] [xxxx] [tracking_node]: TrackingNode started (local CSRT), rate=30.0Hz
```

#### 第五步：启动 3D 位姿估计

```bash
source ~/baige_ws/install/setup.bash && export ROS_DOMAIN_ID=211
ros2 run object_pose_pkg object_pose_node
```

#### 第六步（可选）：启动卡尔曼预测器

用于传送带等动态场景，补偿系统延迟：

```bash
source ~/baige_ws/install/setup.bash && export ROS_DOMAIN_ID=211
ros2 launch kalman_predictor kalman_predictor.launch.py
```

> 如果跳过此步，action_executor 默认使用 `/object_pose/target`。

#### 第七步：启动动作执行器

```bash
source ~/baige_ws/install/setup.bash && export ROS_DOMAIN_ID=211
ros2 run action_executor_pkg action_executor_node
```

> 默认使用 `/object_pose/predicted`（卡尔曼预测输出），如未启动 kalman_predictor，需回退：
> ```bash
> ros2 run action_executor_pkg action_executor_node \
>   --ros-args -p pose_topic:=/object_pose/target -p use_predicted_pose:=False
> ```

#### 第八步：发送测试指令

```bash
source ~/baige_ws/install/setup.bash && export ROS_DOMAIN_ID=211
ros2 service call /vlm/task_command baige_interfaces/srv/VlmCommand \
  "{command: '请找到画面中的红色苹果'}"
```

### 6.2 场景 B：UR 机械臂

此方案需额外安装 3 个外部系统包：

```bash
sudo apt install ros-humble-ur-robot-driver ros-humble-ur-moveit-config
```

#### 使用一键启动脚本（推荐）

```bash
bash ~/baige_ws/src/scripts/ur_launch.sh
```

该脚本自动完成：
1. 启动 UR 驱动（`ur_control.launch.py`）
2. 等待控制器就绪
3. 切换控制器（`scaled_joint_trajectory_controller` → `forward_position_controller`）
4. 启动 MoveIt + Servo
5. 启动 `/servo_node/start_servo` 服务
6. Ctrl+C 后自动清理所有进程

#### 手动启动（分步调试用）

```bash
# 1. 启动 UR 驱动
ros2 launch ur_robot_driver ur_control.launch.py ur_type:=ur5 robot_ip:=192.168.58.100

# 2. 启动 MoveIt + Servo
ros2 launch ur_moveit_config ur_moveit.launch.py ur_type:=ur5 launch_servo:=true

# 3. 切换控制器
ros2 control switch_controllers \
  --deactivate scaled_joint_trajectory_controller \
  --activate forward_position_controller

# 4. 启动 Servo 模式
ros2 service call /servo_node/start_servo std_srvs/srv/Trigger

# 5. 启动 Ruckig 轨迹插值 + ActionServer
ros2 run ruckig_pkg ruckig_position_node
ros2 run ruckig_pkg execute_position_action_node
```

#### UR 场景的算法层

UR 的算法层（VLM、追踪、位姿）与 Piper 场景相同，参照 6.1 节的步骤 3-7。

---

## 7. 测试验证

### 7.1 验证各话题/服务有数据

```bash
# 相机图像频率
ros2 topic hz /camera/color/image_raw

# 追踪结果
ros2 topic echo /tracking/result

# 物体位姿
ros2 topic echo /object_pose/target

# 卡尔曼预测位姿
ros2 topic echo /object_pose/predicted

# VLM 服务
ros2 service call /vlm/task_command baige_interfaces/srv/VlmCommand \
  "{command: '请找到画面中的红色苹果'}"

# 查看 Action 状态
ros2 action list
```

### 7.2 用 RViz 观察

```bash
rviz2 -d ~/baige_ws/src/rviz.rviz
```

可观察 TF 树、物体位姿 Marker、机械臂模型。

### 7.3 查看 TF 树

```bash
ros2 run tf2_tools view_frames
# 生成 frames.pdf，可在当前目录查看
```

### 7.4 端到端测试（模拟器模式）

如果无真机，可启动仿真节点测试：

```bash
# 模拟机械臂（假执行，日志输出）
ros2 run piper_control_pkg sim_piper_node
```

> `sim_piper_node` 接收 `/execute_pose` Action，但不会真的控制电机，仅打印日志用于验证。

---

## 8. 常见问题排查

### 8.1 编译失败

**问题**：`colcon build` 报 `submodule not found`
**解决**：子模块未初始化，执行：
```bash
cd ~/baige_ws/src
git submodule update --init --recursive
```

**问题**：`Could not find a package configuration file provided by "baige_interfaces"`
**解决**：`baige_interfaces` 是其他所有包的基础依赖，需先编译一次：
```bash
colcon build --packages-select baige_interfaces
source install/setup.bash
colcon build --symlink-install
```

### 8.2 运行时问题

**问题**：`ros2 run` 报 `Package 'xxx' not found`
**解决**：工作空间未正确 source：
```bash
source ~/baige_ws/install/setup.bash
```

**问题**：节点找不到话题
**解决**：检查 `ROS_DOMAIN_ID` 是否一致（所有终端必须相同）：
```bash
echo $ROS_DOMAIN_ID  # 应输出 211
```

**问题**：相机话题无数据
**解决**：
1. 检查相机 USB 连接
2. 检查 udev 规则是否安装
3. 确认 launch 文件名匹配相机型号（`gemini2.launch.py`）
4. 查看日志：`ros2 run rqt_console rqt_console`

**问题**：VLM 返回 `success=False`
**解决**：
1. 检查 `API Key` 是否正确设置（`echo $TONGYI_API_KEY`）
2. 检查网络是否能访问 DashScope / Zhipu API
3. 查看模型名称是否有效（`config.py` 中的 `model` 字段）

**问题**：`IOException: could not open port /dev/ttyUSB0`
**解决**：ChangingTek 夹爪的串口问题，仅在 UR + ChangingTek 场景出现。检查：
1. USB 转串口设备是否连接（`ls /dev/ttyUSB*`）
2. 用户是否有串口权限（`sudo usermod -aG dialout $USER`，重新登录生效）

**问题**：动作执行器启动后无反应
**解决**：检查上游节点是否都在运行：
```bash
ros2 node list
# 应包含：vlm_robot_node, tracking_node, object_pose_node, action_executor_node
```

### 8.3 机械臂不移动（Piper）

1. 检查 CAN 接口：`ifconfig can0` 应显示 `UP,RUNNING`
2. 检查日志：`ros2 run rqt_console rqt_console` 过滤 ERROR
3. 检查 `/execute_pose` Action 服务端是否存在：
   ```bash
   ros2 action list | grep execute_pose
   ```

### 8.4 机械臂不移动（UR）

1. 检查网络连通：`ping 192.168.58.100`
2. 检查控制器状态：`ros2 control list_controllers`
3. 确认 `forward_position_controller` 处于 active 状态
4. 确认 `/servo_node/start_servo` 返回 `success=True`
5. 示教器中确认外部控制已启用（CB3 需加载 URCap）

---

## 9. 项目架构速览

### 9.1 数据流主链路

```
相机 (Orbbec Gemini2)
  ├─── /camera/color/image_raw  ──→  vlm_engine, tracking
  └─── /camera/depth/image_raw  ──→  object_pose
       /camera/depth/camera_info

vlm_engine_pkg (AI 大脑)
  ← 用户指令 (/vlm/task_command Service)
  → 启动追踪 (/tracking/start Service)
  → 启动任务 (/action_executor/execute Action)

tracking_pkg (视觉追踪)
  → /tracking/result  ──→  object_pose_pkg

object_pose_pkg (2D → 3D)
  → /object_pose/target  ──→  kalman_predictor (可选)
                                │
                                ├─→ /object_pose/predicted
                                │         │
                                │         ▼
                                │   action_executor_pkg (动作执行)
                                │     ├─→ /execute_pose Action ──→ piper_control / ruckig
                                │     └─→ /gripper Bool       ──→ piper_control (内置)
                                │
                                └─→ action_executor (fallback)
```

### 9.2 包列表及成熟度

| 包 | 状态 | 用途 |
|----|------|------|
| `baige_interfaces` | 稳定 | 公共 ROS 2 接口定义 |
| `vlm_engine_pkg` | 可用 | VLM 推理，自然语言→JSON |
| `tracking_pkg` | 可用 | CSRT 视觉追踪 |
| `object_pose_pkg` | 可用 | 2D bbox + 深度 → 3D 位姿 |
| `action_executor_pkg` | 可用 | JSON → 机械臂指令序列 |
| `kalman_predictor` | 可用 | 卡尔曼滤波 + 前馈预测 |
| `piper_control_pkg` | 可用 | Piper/Q5 CAN 控制 |
| `ruckig_pkg` | 可用 | UR Ruckig 轨迹生成 |
| `gripper_pkg` | 可用 | ChangingTek 串口夹爪 |
| `foundationpose_pkg` | 待完善 | 6-DoF 位姿（替代 object_pose） |
| `moveit_ur_pkg` | 不可用 | 代码不完整 |
| `voice_command_pkg` | 占位 | ASR 未实现 |
| `isaac_sim_adapter_pkg` | 独立模块 | Isaac Sim 桥接 |

### 9.3 关键 ROS 2 接口

**服务：**

| 服务 | 类型 | 调用方 | 服务端 |
|------|------|--------|--------|
| `/vlm/task_command` | `VlmCommand` | 用户/voice_command | vlm_engine |
| `/tracking/start` | `StartTracking` | vlm_engine | tracking |
| `/tracking/stop` | `StopTracking` | vlm_engine | tracking |

**Action：**

| Action | 类型 | 调用方 | 服务端 |
|--------|------|--------|--------|
| `/action_executor/execute` | `ExecuteTaskSequence` | vlm_engine | action_executor |
| `/execute_pose` | `ExecutePose` | action_executor | piper_control / ruckig |

**话题：**

| 话题 | 类型 | 发布方 | 订阅方 |
|------|------|--------|--------|
| `/camera/color/image_raw` | Image | 相机 | vlm_engine, tracking |
| `/camera/depth/image_raw` | Image | 相机 | object_pose |
| `/tracking/result` | TrackingResult | tracking | object_pose |
| `/object_pose/target` | ObjectPoseArray | object_pose | kalman_predictor, action_executor |
| `/object_pose/predicted` | ObjectPoseArray | kalman_predictor | action_executor |
| `/gripper` | Bool | action_executor | piper_control |

---

## 10. 目录结构参考

```
baige_ws/
├── src/                              # 所有源码
│   ├── baige_interfaces/             # ROS 2 接口定义 (msg/srv/action)
│   ├── vlm_engine_pkg/               # VLM 推理节点
│   ├── tracking_pkg/                 # 视觉追踪节点
│   ├── object_pose_pkg/              # 2D→3D 位姿估计
│   ├── action_executor_pkg/          # 任务动作执行
│   ├── kalman_predictor/             # 卡尔曼预测器
│   ├── piper_control_pkg/            # Piper 机械臂控制
│   ├── ruckig_pkg/                   # UR Ruckig 轨迹规划
│   ├── gripper_pkg/                  # ChangingTek 夹爪控制
│   ├── foundationpose_pkg/           # 6-DoF 位姿（待完善）
│   ├── moveit_ur_pkg/                # MoveIt UR（不可用）
│   ├── voice_command_pkg/            # 语音输入（占位）
│   ├── isaac_sim_adapter_pkg/        # Isaac Sim 桥接
│   ├── robotiq_description/          # Robotiq 85 夹爪 URDF
│   ├── camera_driver_pkg/            # Orbbec 相机驱动 (submodule)
│   └── rviz.rviz                     # RViz 配置文件
├── scripts/                          # 启动脚本
│   ├── init_baige_ws.sh              # 工作空间初始化
│   ├── ur_launch.sh                  # UR 一键启动
│   └── ur_servo.yaml                 # UR Servo 配置
├── docs/                             # 文档
│   ├── tutorial.md                   # ← 你正在看的教程
│   ├── usage.md                      # 运行说明
│   ├── dep.md                        # 依赖列表
│   └── packages/                     # 各包详细文档
├── dev_log/                          # 开发日志
│   └── CHANGELOG.md                  # 变更日志
├── requirements.txt                  # Python 依赖
├── setup.cfg                         # 项目配置
├── .env                              # API Key（本地）
└── .gitmodules                       # Git 子模块声明
```

---

## 11. 下一步

1. 阅读 `docs/packages/15_tech_stack.md` 了解技术栈分层
2. 阅读 `PROJECT_OVERVIEW.md` 了解各包成熟度和取舍
3. 阅读 `docs/packages/` 下各包详细文档
4. 熟悉后从 `action_executor_pkg` 开始阅读源码（最接近业务逻辑）

---

*最后更新：2026-05-28*
