# vlm_engine_pkg

VLM 推理引擎 — 系统的核心大脑，接收自然语言指令、拍摄当前相机画面、调用大模型推理，解析返回的 JSON 结果，触发下游追踪和动作执行。

## Overview

`vlm_engine_pkg` 通过 OpenAI 兼容 API 调用多模态大模型 (Qwen3-VL / GLM-4.5V)，支持本地 vLLM 部署、阿里云 DashScope 和智谱 API 三种后端。`MAGPIE_PROMPT` (~300 行系统提示词) 定义了 6 种动作类型 (`moveTo`, `moveOut`, `grip`, `clean`, `release`, `handOver`) 和 JSON 输出格式规范，包含约 20 个 few-shot 示例。

## Dependencies

- ROS: `rclpy`, `sensor_msgs`, `cv_bridge`, `magpie_interfaces`
- Python: `rich`, `openai`, `tiktoken`, `python-dotenv`, `Pillow`

## Interfaces

| Topic/Service/Action | Type | Direction | Description |
|----------------------|------|-----------|-------------|
| `/camera/color/image_raw` | `sensor_msgs/Image` | Sub | 相机彩色图像 |
| `/vlm/debug_image` | `sensor_msgs/Image` | Pub | 带检测框的调试图像 |
| `/preset_pose` | `std_msgs/String` | Pub | 预设位姿指令 (如 "grasp_pose") |
| `/vlm/task_command` | `VlmCommand` (srv) | Server | 接收文本指令，返回 JSON 结果 |
| `/tracking/start` | `StartTracking` (srv) | Client | 启动目标追踪 |
| `/tracking/stop` | `StopTracking` (srv) | Client | 停止追踪 |
| `/executor/task_json` | `std_msgs/String` | Pub | 触发 global_planner 任务 (Topic, 取代 V1 Action) |

## Usage

```bash
# 配置 API Key
export TONGYI_API_KEY="your_key"
export ZHIPU_API_KEY="your_key"

# 启动节点
ros2 run vlm_engine_pkg vlm_engine

# 调用服务
ros2 service call /vlm/task_command magpie_interfaces/srv/VlmCommand \
  "{command: '请找到画面中的红色水杯'}"
```

返回 JSON 格式:
```json
{"say": "我找到了红色杯子", "task": "抓取红色杯子",
 "acts": [["moveTo", "red_cup"], ["grip", "red_cup"], ["release"]],
 "objs": {"red_cup": [248, 497, 383, 912]}}
```

## VLM 模型配置 (config.py)

| 类别 | 模型示例 | API 地址 |
|------|---------|----------|
| 本地 vLLM | qwen3-vl-4b, 30b | `192.168.10.242:12067` |
| DashScope | qwen3-vl-flash/plus/32b/235b | `dashscope.aliyuncs.com` |
| 智谱 API | glm-4.5v | Zhipu BigModel API |

## Key Files

```
vlm_engine_pkg/
├── vlm_engine_pkg/
│   ├── magpie_inference.py      # 主 ROS 节点 (VlmRobotNode)
│   └── vlm_core/
│       ├── chatbot.py          # ChatBot 客户端 (OpenAI API 封装)
│       ├── config.py           # LLM 模型配置 (14 种模型)
│       ├── prompt.py           # 系统提示词
│       ├── vis.py              # 可视化 (画框)
│       └── main.py             # 离线测试脚本
```
