# vlm_engine_pkg — VLM 推理引擎

## 概述

`vlm_engine_pkg` 是整个系统的**核心大脑**，负责接收用户的自然语言指令、拍摄当前相机画面、调用大模型（Vision-Language Model）进行推理，解析返回的 JSON 结果，并触发下游的追踪和动作执行。

## 基础信息

| 项目 | 说明 |
|------|------|
| 构建类型 | `ament_python` |
| Python 依赖 | `rich`, `openai`, `tiktoken`, `python-dotenv`, `Pillow` |
| ROS 依赖 | `rclpy`, `sensor_msgs`, `cv_bridge`, `magpie_interfaces` |
| 启动入口 | `ros2 run vlm_engine_pkg vlm_engine` |

## 文件结构

```
vlm_engine_pkg/
├── vlm_engine_pkg/
│   ├── magpie_inference.py      # 主 ROS 节点 (VlmRobotNode, 332行)
│   └── vlm_core/               # 与 ROS 解耦的核心算法层
│       ├── chatbot.py          # ChatBot 客户端 (OpenAI API 封装)
│       ├── config.py           # LLM 模型配置 (14 种模型)
│       ├── prompt.py           # 系统提示词 (MAGPIE_PROMPT 等)
│       ├── vis.py              # 可视化 (画框)
│       └── main.py             # 离线测试脚本
```

## 核心节点：VlmRobotNode

### 订阅
| 话题 | 类型 | 说明 |
|------|------|------|
| `/camera/color/image_raw` | `sensor_msgs/Image` | 彩色相机图像，存为最新帧 |

### 发布
| 话题 | 类型 | 说明 |
|------|------|------|
| `/vlm/debug_image` | `sensor_msgs/Image` | 画了检测框的调试图像 |
| `/preset_pose` | `std_msgs/String` | 预设位姿指令（如 "grasp_pose"） |

### 服务端（提供）
| 服务 | 类型 | 说明 |
|------|------|------|
| `/vlm/task_command` | `VlmCommand` | 接收文本指令，返回 JSON 结果 |

### 客户端（调用）
| 接口 | 类型 | 说明 |
|------|------|------|
| `/tracking/start` | `StartTracking` | 启动目标追踪 |
| `/tracking/stop` | `StopTracking` | 停止追踪 |
| `/action_executor/execute` | `ExecuteTaskSequence` (Action) | 触发动作执行 |

## 工作流程

```
1. 用户通过 ros2 service call 发送指令到 /vlm/task_command
2. VlmRobotNode 发布 "grasp_pose" 预设位姿指令
3. 将当前相机帧编码为 base64 JPEG
4. 调用 bot.chat(prompt, img_base64) → 请求 VLM
5. 解析返回的 JSON：
   {
     "say": "我找到了红色杯子",
     "task": "抓取红色杯子",
     "acts": [["moveTo", "red_cup"], ["grip", "red_cup"], ["release"]],
     "objs": {"red_cup": [248, 497, 383, 912]}
   }
6. 在 debug_image 上绘制检测框，发布到 /vlm/debug_image
7. 检测到物体后，调用 /tracking/start 启动追踪
8. 异步调用 /action_executor/execute Action 执行任务序列
```

## VLM 模型配置 (`config.py`)

支持 **14 种模型**，分三类：

| 类别 | 模型示例 | API 地址 |
|------|----------|----------|
| **本地 vLLM** | qwen3-vl-4b, 30b, 30b-thinking | `192.168.1.68:14434` / `192.168.10.242:12067` |
| **阿里云 DashScope** | qwen3-vl-flash/plus/32b/235b, qwen-vl-max | `dashscope.aliyuncs.com/compatible-mode/v1` |
| **智谱 API** | glm-4.5v | Zhipu BigModel API |

需要设置环境变量：`TONGYI_API_KEY`, `ZHIPU_API_KEY`

## ChatBot 客户端 (`chatbot.py`)

- 封装 `openai.OpenAI` 兼容客户端
- 支持多轮对话上下文（`use_history`）
- 支持 JSON 模式输出、流式响应
- `json_loads()` 方法自动从回复中提取 JSON
- 支持 token 计数 (tiktoken)

## 核心 Prompt (`prompt.py`)

`MAGPIE_PROMPT` 是约 300 行的系统提示词，定义：
- 可执行的动作类型：`moveTo`, `moveOut`, `grip`, `clean`, `release`, `handOver`
- 输出 JSON 格式规范（`say`, `task`, `acts`, `objs`）
- 约 20 个 few-shot 示例场景（颜色识别、空间关系、多物体操作等）
