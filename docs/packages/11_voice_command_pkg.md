# voice_command_pkg — 语音指令输入

## 概述

`voice_command_pkg` 是语音指令的**预留接口节点**，负责将语音转换为文本并调用 `/vlm/task_command` 服务。当前为 **stub 状态**，ASR 逻辑待完成。

## 基础信息

| 项目 | 说明 |
|------|------|
| 构建类型 | `ament_python` |
| ROS 依赖 | `rclpy`, `magpie_interfaces` |
| 启动入口 | `ros2 run voice_command_pkg voice_command_node` |
| 状态 | **Stub — 语音识别逻辑未实现** |

## 核心节点：VoiceCommandNode

### 客户端（调用）
| 服务 | 说明 |
|------|------|
| `/vlm/task_command` | VLM 指令服务 |

### 架构设计

```
[麦克风] → ASR 引擎 → 文本 → /vlm/task_command → VLM 推理
                                     ↑
                          voice_command_node
```

### 关键方法

| 方法 | 状态 | 说明 |
|------|------|------|
| `get_command_text_from_voice()` | **未实现** | 调用 `raise NotImplementedError` |
| `call_vlm_service(command)` | 已实现 | 向 `/vlm/task_command` 发送指令 |
| `_timer_callback()` | 已实现 | 定时触发语音识别（timer_period=0，默认禁用） |
| `_vlm_response_callback()` | 已实现 | 处理 VLM 响应 |

### 待完成工作

1. 实现 `get_command_text_from_voice()` 方法
   - 麦克风音频采集
   - 调用 ASR / 语音识别 SDK 或本地模型
   - 返回识别文本
2. 设置非零的 `timer_period` 启用定时触发
   - 或改为事件驱动（按键触发/持续监听）

### 当前测试方式

语音指令功能可以直接通过命令行手动调用：

```bash
ros2 service call /vlm/task_command magpie_interfaces/srv/VlmCommand \
  "{command: '请找到画面中的红色苹果'}"
```

`voice_command_pkg` 的作用是将上述手动命令自动化，以语音代替文本输入。
