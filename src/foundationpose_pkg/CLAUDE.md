# foundationpose_pkg — VLM + FoundationPose 远程跟踪架构设计

> **状态**: 设计阶段，尚未修改代码
> **目标**: 远程 FoundationPose C++ 做 6D 位姿估计（已部署） + 远程 VLM 做场景理解（已部署，复用 vlm_engine_pkg）

---

## 一、现状分析

### 1.1 两台远程服务器（均已部署）

```
┌─────────────────────────────────────────────────────────────────┐
│                    远程 GPU 服务器 A                              │
│  FoundationPose ZMQ Server (C++, Docker)                        │
│  ZMQ PUSH/PULL :5555  (收帧)                                    │
│  ZMQ PUB/SUB   :5556  (发结果)                                   │
│  register pipeline: SAM3 分割 → Mesh → FP 注册                   │
│  track pipeline:    hyp_pose → FP 跟踪 (~3ms/frame)              │
└─────────────────────────────────────────────────────────────────┘

┌─────────────────────────────────────────────────────────────────┐
│                    远程 GPU 服务器 B                              │
│  VLM 推理服务 (vLLM, OpenAI-compatible API)                      │
│  HTTP :12067/v1   (qwen3-vl-30b, 192.168.10.242)                │
│  或 DashScope 云端 (dashscope.aliyuncs.com)                      │
│  或 智谱云端 (open.bigmodel.cn)                                  │
└─────────────────────────────────────────────────────────────────┘
```

### 1.2 现有本地代码分析

#### vlm_engine_pkg（VLM 引擎，已可用，**复用而非重写**）

| 文件 | 作用 |
|------|------|
| `vlm_core/chatbot.py` | `ChatBot` 类：封装 OpenAI SDK，streaming + JSON提取 + token计数 |
| `vlm_core/config.py` | LLM 配置：本地 vLLM (192.168.10.242:12067) / DashScope / 智谱 |
| `vlm_core/prompt.py` | System prompts：`MAGPIE_PROMPT`(机械臂规划) / `IMG_TO_BBOX`(目标检测) |
| `magpie_inference.py` | ROS2 节点：订阅相机 → `/vlm/task_command` 服务 → 调 ChatBot → 返回 bbox+acts |

**关键特征**：
- 通信方式：**HTTP/HTTPS**（OpenAI Python SDK，OpenAI-compatible API）
- 图像编码：`cv2.imencode('.jpg')` → base64 → `data:image/jpeg;base64,...`
- 响应格式：streaming JSON，`extract_json()` 提取第一个 `{...}` 块
- 后端的多样性：本地 vLLM（qwen3-vl 4B/30B）、DashScope 云端（qwen3-vl 全系列）、智谱云端（glm-4.5v），统一走 OpenAI SDK

#### foundationpose_pkg（需要修改）

| 文件 | 作用 | 问题 |
|------|------|------|
| `foundation_pose_node.py` | ROS2 节点：订阅 RGB-D → ZMQ 推理 → 发布 PoseStamped | **协议不匹配**：REQ/REP vs PUSH/PULL+PUB/SUB |
| `remote_foundation_pose_client.py` | ZMQ 客户端：init/update/release | **语义不匹配**：init/update/release vs register/track/reset |
| `wsh_fdt_client/` | 独立脚本：Orbbec 相机 → ZMQ → cv2 | 与 ROS 无关，依赖外部模块 |

### 1.3 核心问题

| # | 问题 | 严重程度 | 说明 |
|---|------|:---:|------|
| 1 | **协议不匹配** | 🔴 | 客户端 REQ/REP（同步） vs 服务端 PUSH/PULL+PUB/SUB（异步双通道）|
| 2 | **命令语义不匹配** | 🔴 | 客户端 `init/update/release`（session 模型） vs 服务端 `register/track/reset`（per-object）|
| 3 | **无 VLM 集成** | 🟡 | 没有用 VLM 做物体检测、bbox 提取、跟踪质量判断 |
| 4 | **VLM 基础设施重复造轮子** | 🟡 | 上一版设计新建 vlm_backend 抽象层，但 vlm_engine_pkg 已有成熟的 ChatBot + config + prompt |
| 5 | **无重连机制** | 🟠 | ZMQ 断连后不会自动恢复 |
| 6 | **代码重复** | 🟠 | `remote_foundation_pose_client.py` 与 `wsh_fdt_client/remote_client.py` 重复 |

---

## 二、目标架构

### 2.1 整体架构图

```
┌───────────────────────────────────────────────────────────────────────────┐
│                           本地机器 (Local)                                 │
│                                                                           │
│  ┌──────────┐                                                             │
│  │ RGB-D    │                                                             │
│  │ 相机      │                                                            │
│  └────┬─────┘                                                             │
│       │                                                                   │
│       │  /camera/color/image_raw   /camera/depth/image_raw                │
│       │  /camera/color/camera_info                                        │
│       │                                                                   │
│       ├──────────────────────┬──────────────────────┐                     │
│       ▼                      ▼                      ▼                     │
│  ┌──────────────────┐  ┌──────────────────────────────────────────┐       │
│  │  vlm_engine_pkg   │  │  foundationpose_pkg (重写)               │       │
│  │  (复用, 不改)      │  │                                        │       │
│  │                  │  │  直接 import vlm_engine_pkg.vlm_core:    │       │
│  │  magpie_inference │  │    ChatBot, LLM_CONFIGS, FP_*_PROMPT    │       │
│  │  感知+规划       │  │                                        │       │
│  │                  │  │  ┌─────────────────────────────┐       │       │
│  │  /vlm/task      │  │  │  FoundationPoseBridge        │       │       │
│  │  _command (srv)  │  │  │  ZMQ PUSH (5555) 发帧       │       │       │
│  │                  │  │  │  ZMQ SUB  (5556) 收结果     │       │       │
│  │  → bboxes        │  │  │  register / track / reset   │       │       │
│  │  → object_names  │  │  └─────────────┬───────────────┘       │       │
│  │  → action_plan   │  │                │                        │       │
│  └────────┬─────────┘  │  ┌─────────────┴───────────────┐       │       │
│           │             │  │  状态机                      │       │       │
│           │             │  │  IDLE → REGISTERING          │       │       │
│           │  bbox       │  │       → TRACKING             │       │       │
│           │  +name      │  │       → REREGISTERING        │       │       │
│           └──────────▶  │  │       → ERROR               │       │       │
│                          │  └─────────────┬───────────────┘       │       │
│                          │                │                        │       │
│                          │  ┌─────────────┴───────────────┐       │       │
│                          │  │  VLM 跟踪质量评估 (异步)       │       │       │
│                          │  │  ChatBot → 每N帧检查一次       │       │       │
│                          │  │  → continue / reregister     │       │       │
│                          │  └──────────────────────────────┘       │       │
│                          │                                        │       │
│                          │  输出:                                  │       │
│                          │  /foundation_pose/pose (PoseStamped)    │       │
│                          │  /foundation_pose/status (TrackingStatus)│      │
│                          │  /foundation_pose/bbox_3d (Marker)      │       │
│                          │  TF: camera_link → tracked_object       │       │
│                          └──────────────────────────────────────────┘       │
│                                                                           │
│  ┌──────────────────────────────────────────────────────────────────┐    │
│  │  下游消费者                                                        │    │
│  │  action_executor / kalman_predictor / piper_control / rviz2       │    │
│  │  ◀── /foundation_pose/pose (6-DoF, 替代原来的深度投影 3D 位姿)     │    │
│  └──────────────────────────────────────────────────────────────────┘    │
│                                                                           │
└───────────────────────────────────────────────────────────────────────────┘
         │                                    │
         │  HTTP (OpenAI SDK)                 │  ZMQ TCP
         ▼                                    │
┌──────────────────────┐          ┌───────────┴───────────────────────────┐
│  远程 VLM 服务器       │          │  远程 FoundationPose 服务器             │
│  (GPU 服务器 B)       │          │  (GPU 服务器 A)                        │
│                      │          │                                       │
│  qwen3-vl-30b        │          │  PUSH/PULL :5555  ◀── 收帧             │
│  192.168.10.242:12067│          │  PUB/SUB   :5556  ──▶ 发结果           │
│  OpenAI-compatible   │          │  SAM3 + Hunyuan3D + FoundationPose     │
│   API                │          │                                        │
└──────────────────────┘          └───────────────────────────────────────┘
```

### 2.2 职责划分

| 组件 | 位置 | 通信方式 | 职责 |
|------|------|---------|------|
| **RGB-D 相机驱动** | 本地 | ROS2 topic | 图像采集 |
| **vlm_engine_pkg** | 本地节点 → 远程 VLM | HTTP (OpenAI SDK) | 场景理解、物体检测、bbox 输出、任务规划 |
| **foundationpose_pkg** | 本地节点 → 远程 FP | ZMQ PUSH+SUB | ZMQ 协议通信、register/track 状态机、6D 位姿发布、VLM 跟踪质量评估 |
| **FoundationPose Server** | 远程 GPU A | ZMQ | SAM3 分割、mesh 生成、6D 位姿估计 |
| **VLM Server** | 远程 GPU B | HTTP | qwen3-vl 推理 |

### 2.3 关键设计决策：直接复用 vlm_engine_pkg，不自建 VLM 层

**上一版设计**在 foundationpose_pkg 中新建了 `vlm_backend.py`、`vlm_backend_ollama.py`、`vlm_backend_openai.py` 等抽象层。**这是不必要的**，因为 `vlm_engine_pkg` 已经有：

| vlm_engine_pkg 已有组件 | foundationpose_pkg 直接使用 | 说明 |
|------|------|------|
| `vlm_core/chatbot.py::ChatBot` | `from vlm_engine_pkg.vlm_core.chatbot import ChatBot` | OpenAI SDK 封装，支持 streaming、JSON提取、多后端 |
| `vlm_core/config.py::llm_configs` | `from vlm_engine_pkg.vlm_core.config import llm_configs` | 已配置好本地+云端共 14 个模型 |
| `vlm_core/prompt.py` | 新增 FP 专用 prompt（`FP_DETECT_PROMPT`, `FP_TRACKING_CHECK_PROMPT`）| 复用 prompt 模板风格 |

### 2.4 与 vlm_engine_pkg 现有流程的关系

**现有流程（无 FoundationPose）**：
```
VLM检测物体 → bbox → CSRT 2D跟踪 → 深度投影 → 3D位置(无朝向) → 机械臂执行
```

**目标流程（FoundationPose 替换 CSRT+深度投影）**：
```
VLM检测物体 → bbox + object_name → FoundationPose register → FP track → 6D位姿(位置+朝向) → 机械臂执行
```

**两个包的交互方式**：foundationpose_pkg 提供 ROS2 服务，vlm_engine_pkg（或其他节点）调服务触发 FP 跟踪。两者通过 ROS2 服务/话题松耦合，不互相 import 节点代码。

---

## 三、foundationpose_pkg 内部设计

### 3.1 文件结构（变更后）

```
foundationpose_pkg/
├── foundationpose_pkg/
│   ├── __init__.py
│   ├── foundation_pose_bridge.py    ← [新增] ZMQ PUSH/SUB 通信桥接（替换旧 client）
│   ├── foundation_pose_node.py      ← [重写] 状态机 + VLM集成 + PoseStamped输出
│   ├── fp_prompts.py                ← [新增] FP 专用 VLM prompt（复用 vlm_engine_pkg ChatBot）
│   ├── remote_foundation_pose_client.py  ← [废弃] 旧 REQ/REP 客户端，保留兼容
│   └── types.py                     ← [新增] FoundationPoseResult / TrackingStatusEnum
├── wsh_fdt_client/                  ← [不动] 独立脚本
├── launch/
│   ├── foundation_pose.launch.py    ← [修改] 纯 track 模式（无 VLM）
│   └── foundation_pose_vlm.launch.py ← [新增] VLM + FP 完整模式
├── config/
│   └── fp_params.yaml               ← [新增] 参数默认值
├── meshes/                          ← [不动] 远程服务器管理 mesh，本地不需要
├── package.xml                      ← [修改] 加依赖 vlm_engine_pkg
├── setup.py                         ← [修改] 加 entry points
└── CLAUDE.md                        ← 本文件
```

### 3.2 核心模块：FoundationPoseBridge（ZMQ 通信层）

直接复用 `server.md` 定义的协议：

```python
class FoundationPoseBridge:
    """
    PUSH (5555) 发帧 + SUB (5556) 收结果，匹配 server.md 的 multipart 格式。
    
    用法:
        bridge = FoundationPoseBridge("tcp://remote:5555", "tcp://remote:5556")
        bridge.start()  # 启动后台接收线程
        
        # 异步发送（非阻塞）
        bridge.send_register("f_001", "shoe", K, rgb_jpeg, depth_raw, bbox=[cx,cy,w,h])
        
        # 轮询结果
        result = bridge.receive(timeout_ms=10)
        if result and result.status == "ok":
            pose_4x4 = result.pose  # 16 floats
    """
    
    def __init__(self, push_addr: str, sub_addr: str): ...
    def start(self): ...
    
    # 发送（PUSH → 远程 :5555）
    def send_register(self, frame_id, object_name, K, rgb_jpeg, depth_raw, bbox=None): ...
    def send_track(self, frame_id, object_name, K, rgb_jpeg, depth_raw): ...
    def send_reset(self, frame_id, object_name, K): ...
    
    # 接收（SUB ← 远程 :5556, 非阻塞）
    def receive(self, timeout_ms=10) -> Optional[FoundationPoseResult]: ...
    
    def close(self): ...
```

**与旧 `remote_foundation_pose_client.py` 的根本区别**：

| | 旧 (REQ/REP) | 新 (PUSH + SUB) |
|---|---|---|
| socket 类型 | 1 个 REQ socket | 1 个 PUSH + 1 个 SUB |
| 发送 | `send_multipart` + 等回复 | `send_multipart` 即返回 |
| 接收 | 同步阻塞 `recv_multipart` | 后台线程 poll + 队列 |
| port | 仅 5555 | 5555 发 + 5556 收 |
| 命令 | `init/update/release` | `register/track/reset` |
| 帧格式 | 4-part（无 frame_id） | 5-part（meta 含 type/object/K/depth_raw 等）|
| bbox 支持 | 无 | meta["bbox"] → SAM3 geometric prompt |

### 3.3 状态机（foundation_pose_node.py 核心）

```
                         ┌─────────────┐
                         │    IDLE     │
                         └──────┬──────┘
                                │ trigger (三选一):
                                │  ① /foundation_pose/register 服务被调用
                                │     (vlm_engine_pkg 或其他节点调)
                                │  ② /vlm/task_command 返回 bbox + object_name
                                │  ③ text_prompt 参数 (fallback, 无 VLM)
                                ▼
                         ┌─────────────┐
                         │ REGISTERING │──── send_register(...) ──▶ 轮询 receive()
                         └──────┬──────┘
                                │ status=ok → 缓存 last_pose
                                ▼
                         ┌─────────────┐
                   ┌─────│  TRACKING   │◀─── send_track(...) 每帧发送
                   │     └──────┬──────┘
                   │            │ receive() → status=ok → 发布 PoseStamped
                   │            │
                   │            │ 每 N 帧 (eval_interval):
                   │            │   VLM 异步检查跟踪质量
                   │            │   ├─ continue    → 继续 TRACKING
                   │            │   ├─ reregister  ──┐
                   │            │   └─ giveup      ──┼──▶ IDLE
                   │            │                    │
                   │            │ track 连续失败>阈值 ──┘
                   │            ▼
                   │     ┌──────────────┐
                   └─────│REREGISTERING │──── send_register(...) ──▶ 复用已有 mesh
                         └──────────────┘
```

### 3.4 VLM 集成方式（复用 vlm_engine_pkg.vlm_core）

**不新建 VLM 节点**，而是 `foundation_pose_node.py` 内部直接 import `vlm_engine_pkg.vlm_core`：

```python
# foundation_pose_node.py

from vlm_engine_pkg.vlm_core.chatbot import ChatBot
from vlm_engine_pkg.vlm_core.config import llm_configs
from foundationpose_pkg.fp_prompts import FP_DETECT_PROMPT, FP_TRACKING_CHECK_PROMPT

class FoundationPoseNode(Node):
    def __init__(self):
        # ... 参数读取 ...
        
        # === VLM 部分：复用 vlm_engine_pkg 基础设施 ===
        self._vlm_enabled = self.get_parameter("vlm_enabled").value
        
        if self._vlm_enabled:
            vlm_cfg_key = self.get_parameter("vlm_config_key").value
            vlm_cfg = llm_configs[vlm_cfg_key]  # 直接用已有配置
            
            self._vlm_bot = ChatBot(
                api_key=vlm_cfg["api_key"],
                base_url=vlm_cfg["base_url"],
                model=vlm_cfg["model"],
            )
            self._vlm_bot.set_system_prompt(FP_DETECT_PROMPT)
            
            # VLM 推理线程池（不阻塞 ROS2 spin）
            self._vlm_executor = ThreadPoolExecutor(max_workers=1)
    
    def _do_vlm_detect(self, rgb_bgr: np.ndarray) -> dict:
        """
        调用 VLM 做初始物体检测。
        复用 vlm_engine_pkg 的 base64 编码 + ChatBot.chat() 模式。
        
        Returns: {"object_name": str, "bbox": [cx,cy,w,h], "confidence": float}
        """
        # base64 编码（与 vlm_engine_pkg 完全相同的模式）
        _, jpeg_bytes = cv2.imencode('.jpg', rgb_bgr)
        img_b64 = base64.b64encode(jpeg_bytes).decode()
        
        prompt = f"Detect the most prominent object. Return JSON."
        result_text = self._vlm_bot.chat(prompt, img_b64)
        return self._vlm_bot.extract_json(result_text)
    
    def _do_vlm_tracking_check(self, rgb_bgr, object_name, pose) -> dict:
        """
        调用 VLM 评估跟踪质量（异步，不阻塞 track 循环）。
        
        Returns: {"tracking_ok": bool, "suggestion": "continue|reregister|giveup"}
        """
        self._vlm_bot.set_system_prompt(FP_TRACKING_CHECK_PROMPT)
        # ... base64 编码 ...
        # 在线程池中执行
        future = self._vlm_executor.submit(
            self._vlm_bot.chat, prompt, img_b64
        )
        # 结果在回调中处理
```

**为什么这样做而不是新建 vlm_decision_node？**

| 方案 | 优点 | 缺点 |
|------|------|------|
| 新建独立 vlm_decision_node | 解耦 | 需要定义消息接口、两个节点间通信、VLM 后端重复实现 |
| **直接 import vlm_engine_pkg** | 零重复代码、一个节点内完成所有逻辑、已有配置直接用 | foundationpose_pkg 依赖 vlm_engine_pkg |

选择后者，因为两个包在同一个工作空间内，且 vlm_engine_pkg 的 ChatBot + config 已经过验证。

### 3.5 FP 专用 VLM Prompt（fp_prompts.py，新增）

```python
# 输入给 qwen3-vl / glm-4.5v 的 system prompt
# 风格与 vlm_engine_pkg/prompt.py 一致

FP_DETECT_PROMPT = """
You are a robot perception system. Look at the image and:

1. Identify the most prominent graspable/manipulable object.
2. Output a bounding box in normalized coordinates [0, 1].

Return JSON only:
{
  "object_name": "short description, e.g. 'red_mug' or 'blue_screwdriver'",
  "bbox": [center_x, center_y, width, height],  // normalized 0-1
  "confidence": 0.0-1.0
}

Rules:
- object_name: use underscores, keep it short and descriptive (max 3 words)
- bbox: center_x, center_y are the center of the object; width, height are its extent
- Only include ONE object (the most prominent one)
"""

FP_TRACKING_CHECK_PROMPT = """
You are monitoring a 6-DoF object tracking system.

The object being tracked is: {object_name}
Current approximate pose (camera frame): {pose_summary}

Look at the current image and evaluate whether the object is still being tracked correctly.

Consider:
- Is the object still in frame?
- Is it occluded?
- Has lighting changed dramatically?
- Has the object moved too fast?

Return JSON only:
{
  "tracking_ok": true/false,
  "reason": "short explanation if tracking_ok is false",
  "suggestion": "continue" | "reregister" | "giveup"
}

IMPORTANT:
- "continue": tracking looks fine, keep going
- "reregister": object is still visible but tracking seems off, re-run registration
- "giveup": object is gone from frame or completely occluded, stop tracking
"""
```

### 3.6 ROS2 接口

**订阅（与旧版兼容 + 新增）**：

| 话题 | 类型 | 说明 |
|------|------|------|
| `/camera/color/image_raw` | `sensor_msgs/Image` | RGB（VLM 评估用 + 发送给 FP 服务器） |
| `/camera/depth/image_raw` | `sensor_msgs/Image` | Depth（发送给 FP 服务器） |
| `/camera/color/camera_info` | `sensor_msgs/CameraInfo` | 内参 K |
| `/vlm/task_command` | `magpie_interfaces/srv/VlmCommand` | **[新增订阅]** 监听 VLM 服务调用结果，提取 bbox+object_name 触发 FP register |

**发布**：

| 话题/TF | 类型 | 说明 |
|------|------|------|
| `/foundation_pose/pose` | `geometry_msgs/PoseStamped` | 6-DoF 位姿（替代 object_pose_pkg 的深度投影位姿） |
| `/foundation_pose/status` | `std_msgs/String`（JSON） | 跟踪状态：IDLE/REGISTERING/TRACKING/ERROR + proc_ms |
| `/foundation_pose/bbox_3d` | `visualization_msgs/Marker` | draw_pose 的 3D bbox（rviz2 可视化） |
| TF `camera_link` → `tracked_object` | `tf2_msgs/TFMessage` | 物体 TF |

**服务**：

| 服务 | 类型 | 说明 |
|------|------|------|
| `/foundation_pose/register` | 自定义 `RegisterObject.srv` | 手动触发 register：`object_name` + 可选 `bbox`[cx,cy,w,h] |
| `/foundation_pose/reset` | `std_srvs/Trigger` | 重置状态到 IDLE |

### 3.7 主循环流程

```
Node 启动
  │
  ├─ 1. 参数:
  │     zmq_push_addr: "tcp://<fp_ip>:5555"
  │     zmq_sub_addr:  "tcp://<fp_ip>:5556"
  │     vlm_enabled: true/false
  │     vlm_config_key: "qwen3-vl-30b-instruct-4090"  (对应 vlm_engine_pkg 的 llm_configs key)
  │     eval_interval: 30  (VLM 检查跟踪质量的帧间隔)
  │     text_prompt: ""     (vlm_enabled=false 时的 fallback)
  │
  ├─ 2. 创建 ChatBot (vlm_enabled=true 时):
  │     cfg = llm_configs[vlm_config_key]
  │     self._vlm_bot = ChatBot(api_key=cfg["api_key"], base_url=cfg["base_url"], model=cfg["model"])
  │
  ├─ 3. 创建 FoundationPoseBridge → bridge.start()
  │
  ├─ 4. 等待 CameraInfo → 缓存 K
  │
  ├─ 5. 状态机 = IDLE
  │     │
  │     ├─ 等待触发:
  │     │   ├─ A) /foundation_pose/register 服务调用 (object_name, bbox)
  │     │   ├─ B) 自动检测 (vlm_enabled + auto_register):
  │     │   │     缓存最新 RGB 帧 → _do_vlm_detect() → object_name + bbox
  │     │   └─ C) text_prompt 参数 (fallback, bbox 为空, SAM3 用 text_prompt 分割)
  │     │
  │     └─ → REGISTERING
  │
  ├─ 6. REGISTERING:
  │     bridge.send_register(frame_id, object_name, K, jpeg_bytes, depth_raw, bbox)
  │     # bbox 传给远程服务器 → meta["bbox"] → sam3_bridge.py --box → SAM3 geometric prompt
  │     轮询 bridge.receive() 等待 status=ok
  │     缓存 last_pose = result.pose
  │     发布状态 REGISTERING
  │     → TRACKING
  │
  ├─ 7. TRACKING 主循环 (每收到同步 RGB-D 帧):
  │     │
  │     ├─ 处理积压的 PUB 结果
  │     │
  │     ├─ 编码 + 发送: bridge.send_track(next_frame_id, object, K, jpeg_bytes, depth_raw)
  │     │
  │     ├─ 有结果 → 更新 last_pose → 发布 PoseStamped + TF + bbox_3d
  │     │
  │     └─ 每 eval_interval 帧:
  │          if vlm_enabled:
  │            self._vlm_executor.submit(self._do_vlm_tracking_check, rgb, object, last_pose)
  │            # 异步执行，不阻塞 track 循环
  │            # 回调中处理: continue(忽略) / reregister(→ REREGISTERING) / giveup(→ IDLE)
  │
  └─ 8. 关闭:
        bridge.close()
```

### 3.8 参数

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `zmq_push_addr` | `tcp://127.0.0.1:5555` | FP 服务器 PUSH 地址 |
| `zmq_sub_addr` | `tcp://127.0.0.1:5556` | FP 服务器 PUB 地址 |
| `vlm_enabled` | `true` | 是否启用 VLM |
| `vlm_config_key` | `qwen3-vl-30b-instruct-4090` | VLM 配置 key（对应 `llm_configs`） |
| `eval_interval` | `30` | VLM 检查跟踪质量的帧间隔 |
| `auto_register` | `true` | 是否开机自动用 VLM 检测并注册 |
| `text_prompt` | `""` | Fallback object 描述（vlm_enabled=false 时用） |
| `track_only` | `false` | 跳过 register，直接 track（需已有 object 状态） |
| `max_consecutive_errors` | `10` | 连续 track 失败阈值 → IDLE |
| `zmq_result_timeout_ms` | `5000` | register 等待结果的超时 |
| `publish_tf` | `false` | 是否发布 TF |
| `pose_frame_id` | `camera_link` | 输出位姿 frame_id |
| `max_update_rate_hz` | `0.0` | 频率限制（0=不限） |
| `depth_scale_to_mm` | `1000.0` | 32FC1→uint16 缩放 |

---

## 四、两个 VLM Prompt 的调用时机

```
时间线:
───────────────────────────────────────────────────────────────────────────

T0: 节点启动
  │
  ├─ [VLM 调用 1: 初始物体检测]
  │   触发: auto_register=true 或 /foundation_pose/register 服务调用
  │   输入: RGB 图像 (单帧)
  │   Prompt: FP_DETECT_PROMPT
  │   输出: object_name + bbox[cx,cy,w,h] (归一化)
  │   VLM 耗时: ~500ms-2s (本地 vLLM) 或 ~1-3s (DashScope)
  │
  ├─→ register 帧发送到 FP 服务器 (bbox 传给 SAM3 做 geometric prompt 分割)
  │   FP 服务器耗时: SAM3(~500ms) + mesh准备(缓存命中时跳过) + register(~600ms)
  │   总计首次: ~1-3s
  │
  ├─→ 进入 TRACKING
  │
T1-Tn: Track 帧 (每 33ms 一帧 @30fps)
  │
  │   帧 #30, #60, #90, ... (每 eval_interval):
  │
  ├─ [VLM 调用 2-N: 跟踪质量评估]
  │   触发: frame_counter % eval_interval == 0
  │   输入: RGB 图像 (当前帧) + object_name + pose_summary
  │   Prompt: FP_TRACKING_CHECK_PROMPT
  │   输出: {tracking_ok, suggestion: continue|reregister|giveup}
  │   执行方式: 线程池异步 (不阻塞 track 循环)
  │   回调处理:
  │     continue   → 无操作，继续 track
  │     reregister → 状态机 → REREGISTERING (用同一 object_name+bbox 重新 register)
  │     giveup     → 状态机 → IDLE
  │
  └─→ 继续 TRACKING
```

---

## 五、与现有 vlm_engine_pkg 工作流的配合

### 5.1 与 magpie_inference.py 的关系

`magpie_inference.py` 的工作流：

```
用户命令 ("找到白色方块")
    │
    ▼
/vlm/task_command 服务
    │
    ▼
ChatBot.chat(MAGPIE_PROMPT, rgb_image)  →  {say, task, acts, objs}
    │
    ├── objs: {"white_block": [400, 347, 472, 492]}  ← 绝对像素坐标 bbox
    │
    ├── /tracking/start (CSRT 2D 跟踪)
    │
    └── /action_executor/execute (执行动作序列)
```

**FP 集成后的增强**：在 `/tracking/start` 之外，也可以（或改为）调用 `/foundation_pose/register` 进行 6D 跟踪。两者可以并行：

```
VLM 检测 → bbox
    │
    ├── /tracking/start (CSRT, 2D, 已有)
    │
    └── /foundation_pose/register (FP, 6D, 新增)
           │
           ▼
        /foundation_pose/pose (PoseStamped, 6-DoF)
```

下游的 `action_executor` 可以选择用 FP 的 6D 位姿（而不是 `object_pose_pkg` 的深度投影 3D 位置），获得精确的朝向信息，这对抓取任务至关重要。

### 5.2 两个包如何配合（松耦合）

```
vlm_engine_pkg                     foundationpose_pkg
    │                                    │
    │  /vlm/task_command                 │
    │  (已有的 VLM 推理服务)              │
    │                                    │
    │  返回 objs: bboxes                 │
    │  + object_names                    │
    │                                    │
    ├──── ROS2 服务调用 ─────────────▶   │
    │    /foundation_pose/register       │
    │    (object_name, bbox)             │
    │                                    ├── ZMQ → FP 服务器
    │                                    ├── register + track
    │                                    ├── 发布 PoseStamped
    │                                    │
    │  /foundation_pose/pose ◀───────────┤
    │  (供 action_executor 消费)         │
```

**关键**：foundationpose_pkg **不修改** vlm_engine_pkg 的任何代码。它只是：
1. 提供服务接口供 vlm_engine_pkg（或其他节点）调用
2. 内部 import vlm_engine_pkg 的 ChatBot + config 做自己的 VLM 质量评估
3. 输出标准的 ROS2 PoseStamped，下游节点无需改动

---

## 六、实现计划

### Phase 1（P0）：协议层 — 能通信

**文件**：`foundation_pose_bridge.py`

- ZMQ PUSH + SUB 双通道
- multipart 格式严格匹配 server.md
- 后台接收线程 + 结果队列
- `send_register()`、`send_track()`、`send_reset()`

**测试**：独立脚本直连远程 FP 服务器，发送 register → 收到 pose → 发送 track → 收到连续 pose

### Phase 2（P0）：跟踪节点重写 — 能跟踪

**文件**：`foundation_pose_node.py`

- 状态机（IDLE/REGISTERING/TRACKING/REREGISTERING/ERROR）
- 异步收发：每帧 send_track + drain receive queue
- PoseStamped + TF + bbox_3d 输出
- `/foundation_pose/register` 服务（外部触发）
- text_prompt fallback（无 VLM 时）

**测试**：ros2 launch → 手动调 register 服务 → 检查 /foundation_pose/pose 输出

### Phase 3（P1）：VLM 初始检测集成 — 能自动发现物体

**文件**：`fp_prompts.py`、修改 `foundation_pose_node.py`

- 添加 `FP_DETECT_PROMPT`
- 节点内 import `vlm_engine_pkg.vlm_core.chatbot.ChatBot` + `config.llm_configs`
- `auto_register=true` 时自动调 VLM 检测物体 → 提取 bbox → 触发 register
- bbox 转为归一化 [cx,cy,w,h] 传入 meta["bbox"]

**测试**：启动节点 → 自动 VLM 检测 → register → track → 验证 bbox 辅助 SAM3 分割效果

### Phase 4（P1）：Launch 文件 + 配置

**文件**：`launch/foundation_pose_vlm.launch.py`、`config/fp_params.yaml`

**测试**：`ros2 launch foundationpose_pkg foundation_pose_vlm.launch.py` 一键启动

### Phase 5（P2）：VLM 跟踪质量评估 — 能自我修复

**文件**：`fp_prompts.py`（加 `FP_TRACKING_CHECK_PROMPT`）、修改 `foundation_pose_node.py`

- 每 eval_interval 帧异步调 VLM 检查跟踪质量
- 根据返回的 suggestion 执行 continue/reregister/giveup

### Phase 6（P2）：鲁棒性增强

- ZMQ 断连自动重连（exponential backoff）
- Heartbeat 检测
- frame_id 去重（PUB 乱序到达时丢弃旧结果）

### Phase 7（P3）：可视化与调试

- `/foundation_pose/debug_image` 话题：FP 的 draw_pose 投影到图像上
- 延迟拆解日志（t_encode + t_network + t_server + t_decode）

---

## 七、启动命令（目标效果）

### 前置条件

```bash
# 远程 FP 服务器已运行
# PULL :5555, PUB :5556

# 远程 VLM 服务器已运行（vLLM）
# http://192.168.10.242:12067/v1

# 验证连通
nc -zv <fp_ip> 5555
nc -zv <fp_ip> 5556
curl http://192.168.10.242:12067/v1/models
```

### 方案 A：VLM + FP 完整模式（推荐）

```bash
# 终端 1: FP 远程跟踪节点（内部自带 VLM 能力）
ros2 launch foundationpose_pkg foundation_pose_vlm.launch.py \
    zmq_push_addr:="tcp://<fp_ip>:5555" \
    zmq_sub_addr:="tcp://<fp_ip>:5556" \
    vlm_enabled:=true \
    vlm_config_key:="qwen3-vl-30b-instruct-4090"

# 终端 2: 相机
ros2 launch camera_driver realsense.launch.py

# 终端 3: 可视化
rviz2
```

### 方案 B：纯 Track 模式（无 VLM，手动 trigger）

```bash
ros2 launch foundationpose_pkg foundation_pose.launch.py \
    zmq_push_addr:="tcp://<fp_ip>:5555" \
    zmq_sub_addr:="tcp://<fp_ip>:5556" \
    vlm_enabled:=false \
    text_prompt:="red mug"

# 手动触发注册
ros2 service call /foundation_pose/register \
    foundationpose_pkg/srv/RegisterObject "{object_name: 'red_mug', bbox: [0.5, 0.4, 0.2, 0.15]}"
```

### 方案 C：使用 DashScope 云端 VLM

```bash
export TONGYI_API_KEY="sk-xxx"

ros2 launch foundationpose_pkg foundation_pose_vlm.launch.py \
    zmq_push_addr:="tcp://<fp_ip>:5555" \
    zmq_sub_addr:="tcp://<fp_ip>:5556" \
    vlm_config_key:="qwen3-vl-flash"   # 使用 DashScope 配置
```

---

## 八、风险与应对

| 风险 | 影响 | 应对 |
|------|------|------|
| **ZMQ 协议不匹配** | 完全无法通信 | Phase 1 最优先，独立脚本先验证 |
| **VLM 推理慢** (500ms-3s) | 不能同步阻塞 track 循环 | 线程池异步 + 仅抽样评估（每 30 帧）|
| **VLM bbox 不准** | SAM3 分割区域错 → register 失败 | bbox 是可选辅助（SAM3 还会用 text_prompt），不传 bbox 时退化为纯 text 分割 |
| **register 耗时长** (首次 ~2min) | 初始等待久 | 远程服务器预缓存 mesh（`--mesh-dir`），首次后缓存命中 |
| **依赖 vlm_engine_pkg** | foundationpose_pkg 不能独立编译 | 两个包在同一 workspace，`package.xml` 加 `<depend>vlm_engine_pkg</depend>` |
| **VLM 误判跟踪质量** | 不该 reregister 时触发 | 连续 N 次 VLM 都建议 reregister 才执行 + 手动 override 服务 |
| **PUB 丢消息** | 位姿不更新 | frame_id 校验 + receive 队列去重 |

---

## 九、测试策略

### 9.1 ZMQ 协议层独立测试

```bash
# 在 foundationpose_pkg 目录下
python3 -c "
from foundationpose_pkg.foundation_pose_bridge import FoundationPoseBridge
import cv2, numpy as np, time

bridge = FoundationPoseBridge('tcp://<fp_ip>:5555', 'tcp://<fp_ip>:5556')
bridge.start()

# 用测试图片
rgb = cv2.imread('test_rgb.jpg')
depth = np.fromfile('test_depth.raw', dtype=np.uint16).reshape(480, 848)
K = [[612,0,424],[0,612,240],[0,0,1]]
jpeg = cv2.imencode('.jpg', rgb, [cv2.IMWRITE_JPEG_QUALITY,80])[1].tobytes()

# Register
bridge.send_register('f_001', 'shoe', K, jpeg, depth.tobytes())
t0 = time.time()
while time.time() - t0 < 15:
    r = bridge.receive()
    if r and r.frame_id == 'f_001':
        print(f'Register OK: pose={r.pose[:4]}..., dims={r.object_dims}, ms={r.proc_ms}')
        break
    time.sleep(0.01)

# Track x10
for i in range(10):
    bridge.send_track(f'f_{i+2:03d}', 'shoe', K, jpeg, depth.tobytes())
    time.sleep(0.05)
    r = bridge.receive()
    if r:
        print(f'Track {r.frame_id}: status={r.status}, ms={r.proc_ms}')

bridge.close()
"
```

### 9.2 VLM 集成测试（本地，不依赖 ROS）

```bash
python3 -c "
from vlm_engine_pkg.vlm_core.chatbot import ChatBot
from vlm_engine_pkg.vlm_core.config import llm_configs
from foundationpose_pkg.fp_prompts import FP_DETECT_PROMPT
import cv2, base64

cfg = llm_configs['qwen3-vl-30b-instruct-4090']
bot = ChatBot(api_key=cfg['api_key'], base_url=cfg['base_url'], model=cfg['model'])
bot.set_system_prompt(FP_DETECT_PROMPT)

rgb = cv2.imread('test_rgb.jpg')
_, jpeg = cv2.imencode('.jpg', rgb)
img_b64 = base64.b64encode(jpeg).decode()

result = bot.chat('Detect the object.', img_b64)
parsed = bot.extract_json(result)
print(f'Detected: {parsed}')
"
```

### 9.3 端到端测试

```bash
ros2 launch foundationpose_pkg foundation_pose_vlm.launch.py
ros2 topic echo /foundation_pose/pose
ros2 topic echo /foundation_pose/status
ros2 topic echo /foundation_pose/bbox_3d
```
