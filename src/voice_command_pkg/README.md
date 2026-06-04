# voice_command_pkg

语音指令输入 — 将语音转换为文本并调用 `/vlm/task_command` 服务。当前为 stub 状态，ASR 逻辑待完成。

## Overview

`voice_command_pkg` 提供从麦克风到 VLM 的语音指令通道。节点目前实现了解析框架和服务调用逻辑 (已可用)，但 `get_command_text_from_voice()` 方法抛出 `NotImplementedError`，ASR 引擎集成待完成。当前可通过手动调用服务实现等价功能。

## Dependencies

- ROS: `rclpy`, `magpie_interfaces`

## Interfaces

| Topic/Service | Type | Direction | Description |
|---------------|------|-----------|-------------|
| `/vlm/task_command` | `VlmCommand` (srv) | Client | VLM 指令服务 |

## Usage

```bash
ros2 run voice_command_pkg voice_command_node
```

当前手动测试等效命令:
```bash
ros2 service call /vlm/task_command magpie_interfaces/srv/VlmCommand \
  "{command: '请找到画面中的红色苹果'}"
```

## Key Files

```
voice_command_pkg/
├── voice_command_pkg/
│   └── voice_command_node.py     # ROS 2 节点 (stub)
```
