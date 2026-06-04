# Magpie Workspace (VLM + Tracking)

当前分支为后续适配星动纪元Q5双臂机器人而开发的的上肢Magpie大模型迁移分支，这是一个基于 ROS 2 的机器人工作空间，集成了视觉语言大模型 (VLM) 和目标跟踪功能。项目旨在通过自然语言指令让机器人理解环境、检测物体并进行持续跟踪。

## ✨ 主要功能

* **VLM 智能感知 (`vlm_engine_pkg`)**: 集成 Qwen-VL (通义千问视觉模型) 等多模态大模型，能够理解复杂的自然语言指令，识别图像中的物体并返回边界框。
* **鲁棒目标跟踪 (`tracking_pkg` & `pytracking-fix`)**: 使用 PyTracking 算法库，能够基于 VLM 提供的初始目标位置进行长时、稳定的视觉跟踪。
* **Orbbec 相机支持 (`camera_driver_pkg`)**: 集成了 Orbbec SDK ROS 2 驱动，支持 RGB-D 相机数据获取。
* **自定义接口 (`magpie_interfaces`)**: 定义了用于推理结果、跟踪控制和 VLM 指令交互的 ROS 2 消息与服务。

## 📂 目录结构

```text
src/
├── magpie_interfaces/       # 自定义 ROS 2 消息 (msg) 和 服务 (srv)
├── camera_driver_pkg/      # Orbbec 相机驱动包 (OrbbecSDK_ROS2)
├── pytracking-fix/         # 目标跟踪算法服务 (独立 Python 服务)
├── tracking_pkg/           # ROS 2 跟踪节点 (与 pytracking-fix 通信)
└── vlm_engine_pkg/         # VLM 推理节点 (调用大模型 API)
```

## 🛠️ 环境依赖

* **操作系统**: Ubuntu 22.04 (推荐)
* **ROS 版本**: ROS 2 Humble / Jazzy
* **Python**: Python 3.10+
* **依赖工具**:  `colcon` (ROS 2 构建工具)

## 🚀 安装与构建

1. **克隆代码库** (假设已在工作空间根目录):

   ```bash
    git clone --recurse-submodules -b feature/q5-dual-arm --single-branch https://gitee.com/oscarwsh/magpie_ros2_humble.git magpie_ws
    cd magpie_ws/
   ```
2. **安装 ROS 依赖**:

   ```bash
   rosdep update
   rosdep install --from-paths src --ignore-src -r -y
   ```
3. **设置相继udev规则**
    ```bash
    cd  ~/magpie_ws/src/camera_driver_pkg/OrbbecSDK_ROS2/orbbec_camera/scripts
    sudo bash install_udev_rules.sh
    sudo udevadm control --reload-rules && sudo udevadm trigger
    ```
3. **构建工作空间**:

   ```bash
   colcon build --symlink-install
   source install/setup.bash
   ```

## ⚙️ 配置说明

在使用 VLM 功能前，需要配置大模型 API Key。
请在 `src/vlm_engine_pkg/vlm_engine_pkg/vlm_core/config.py` 或通过环境变量设置：

```bash
export TONGYI_API_KEY="your_dashscope_api_key"
export ZHIPU_API_KEY="your_zhipu_api_key"
```

## ▶️ 运行指南

建议使用多个终端分别运行各模块：

### 1. 启动相机

```bash
ros2 launch orbbec_camera orbbec_camera.launch.py
```

*(注意：请根据实际相机型号选择对应的 launch 文件)*

### 2. 启动 VLM 引擎节点

负责处理自然语言指令和视觉识别。

```bash
ros2 run vlm_engine_pkg vlm_robot_node
```

### 3. 启动跟踪控制节点

负责连接 ROS 系统与跟踪算法服务。

```bash
ros2 run tracking_pkg tracking_node
```

## 📡 接口说明

### VLM 指令服务 (`/vlm/task_command`)

* **类型**: `magpie_interfaces/srv/VlmCommand`
* **描述**: 发送自然语言指令，返回 JSON 格式的识别结果。
* **示例**: "请找到画面中的红色水杯"

### 开启跟踪服务 (`/tracking/start`)

* **类型**: `magpie_interfaces/srv/StartTracking`
* **描述**: 提供图像和边界框 (bbox)，初始化跟踪器。

### 停止跟踪服务 (`/tracking/stop`)

* **类型**: `magpie_interfaces/srv/StopTracking`
* **描述**: 停止当前的跟踪任务。

### 跟踪结果话题 (`/tracking/result`)

* **类型**: `magpie_interfaces/msg/TrackingResult`
* **描述**: 实时发布跟踪目标的边界框和状态。

## 🧪 测试验证

系统启动后，可以在新的终端中使用 `ros2 service call` 发送测试指令：

**测试 VLM 识别能力：**

```bash
ros2 service call /vlm/task_command magpie_interfaces/srv/VlmCommand "{command: '请找到画面中的人'}"
```

**预期结果：**
终端应返回 `success=True` 以及包含物体坐标的 JSON 字符串。同时，`/vlm/debug_image` 话题将发布画有检测框的图像。
