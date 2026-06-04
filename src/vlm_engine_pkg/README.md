# VLM Engine Package 使用说明

## 📦 包概述

`vlm_engine_pkg` 是一个基于 ROS 2 的视觉语言模型（VLM）推理节点，集成了 Qwen-VL 等多模态大模型，能够理解自然语言指令并识别图像中的物体。

## 🚀 启动节点

### 基本启动命令

```bash
# 确保已 source 工作空间
source install/setup.bash

# 启动 VLM 引擎节点
ros2 run vlm_engine_pkg vlm_engine
```

### 启动前提条件

在启动 VLM 节点之前，需要确保：

1. **相机节点已启动**（如果使用实际相机）：

   ```bash
   ros2 launch orbbec_camera orbbec_camera.launch.py
   ```
2. **API Key 已配置**：

   - 在 `src/vlm_engine_pkg/vlm_engine_pkg/vlm_core/config.py` 中配置
   - 或通过环境变量设置：
     ```bash
     export TONGYI_API_KEY="your_dashscope_api_key"
     export ZHIPU_API_KEY="your_zhipu_api_key"
     ```
3. **相机图像话题可用**：

   - VLM 节点订阅 `/camera/color/image_raw` 话题
   - 确保该话题正在发布图像数据

### 节点启动后的行为

- 节点名称：`vlm_robot_node`
- 订阅话题：`/camera/color/image_raw`（相机彩色图像）
- 发布话题：`/vlm/debug_image`（带检测框的可视化图像）
- 提供服务：`/vlm/task_command`（VLM 指令服务）

启动成功后，终端会显示：

```
[INFO] VLM Robot Node 已启动，等待指令...
```

## 📡 手动调用服务

### 服务接口信息

- **服务名称**：`/vlm/task_command`
- **服务类型**：`magpie_interfaces/srv/VlmCommand`

### 服务请求字段

```yaml
command: string  # 发送给 VLM 的自然语言指令
```

### 服务响应字段

```yaml
success: bool           # 是否处理成功
result_json: string     # LLM 返回的 JSON 结果字符串
message: string         # 附加信息（如错误描述）
```

### 调用示例

#### 示例 1：查找白色方块

```bash
ros2 service call /vlm/task_command magpie_interfaces/srv/VlmCommand \
  "{command: '请找到画面中的白色方块'}"
```

#### 示例 2：查找红色水杯

```bash
ros2 service call /vlm/task_command magpie_interfaces/srv/VlmCommand \
  "{command: '请找到画面中的红色水杯'}"
```

#### 示例 3：查找黄色玩偶

```bash
ros2 service call /vlm/task_command magpie_interfaces/srv/VlmCommand \
  "{command: '请找到画面中的黄色玩偶'}"
```

### 返回结果格式

服务成功调用后，`result_json` 字段包含 JSON 格式的识别结果，例如：

```json
{
  "say": "目标物体为白色方块",
  "task": "移动到白色方块",
  "acts": [
    ["moveTo", "white_block"]
  ],
  "objs": {
    "white_block": [400, 347, 472, 492]
  }
}
```

其中：

- `say`: VLM 的回复文本
- `task`: 任务描述
- `acts`: 动作序列（供 ActionExecutor 使用）
- `objs`: 检测到的物体及其边界框坐标 `[x1, y1, x2, y2]`

## 🔄 自动工作流程

当 VLM 检测到物体后，节点会自动：

1. **启动跟踪**：调用 `/tracking/start` 服务，使用检测到的 bbox 初始化跟踪器
2. **触发动作执行**：异步调用 `/action_executor/execute` Action，执行任务序列

## 🛠️ 调试与监控

### 查看节点信息

```bash
ros2 node info /vlm_robot_node
```

### 查看服务列表

```bash
ros2 service list | grep vlm
```

### 查看调试图像

```bash
# 使用 rviz2 查看
rviz2

# 或使用 image_view
ros2 run rqt_image_view rqt_image_view /vlm/debug_image
```

### 查看日志

节点运行时的日志会显示：

- 收到的指令内容
- LLM 处理耗时
- 解析结果
- 跟踪启动状态
- ActionExecutor 执行进度

## ⚠️ 常见问题

### 1. 节点启动后提示"尚未收到摄像头图像"

**原因**：相机话题 `/camera/color/image_raw` 没有数据

**解决**：

- 检查相机节点是否正常运行
- 使用 `ros2 topic echo /camera/color/image_raw --once` 验证话题是否有数据

### 2. API Key 错误

**原因**：未正确配置 API Key 或 Key 无效

**解决**：

- 检查环境变量或配置文件中的 API Key
- 确认 API Key 有效且有足够额度

### 3. LLM 返回结果解析失败

**原因**：VLM 返回的 JSON 格式不符合预期

**解决**：

- 查看节点日志中的原始返回结果
- 检查 VLM 提示词配置是否正确

## 📝 相关节点

- **跟踪节点**：`ros2 run tracking_pkg tracking_node`
- **位姿节点**：`ros2 run object_pose_pkg object_pose_node`
- **动作执行节点**：`ros2 run action_executor_pkg action_executor_node`

## 🔗 相关话题与服务

- **订阅**：
  - `/camera/color/image_raw` (sensor_msgs/Image)
- **发布**：
  - `/vlm/debug_image` (sensor_msgs/Image)
- **服务**：
  - `/vlm/task_command` (magpie_interfaces/srv/VlmCommand)
- **客户端调用**：
  - `/tracking/start` (magpie_interfaces/srv/StartTracking)
  - `/tracking/stop` (magpie_interfaces/srv/StopTracking)
- **Action 客户端**：
  - `/action_executor/execute` (magpie_interfaces/action/ExecuteTaskSequence)
