# FoundationPose + SAM-HQ 客户端集成设计

> **状态**: 实现中
> **目标**: 为 magpie_srv 的 FoundationPose (ZMQ REQ/REP) 和 SAM-HQ (HTTP) 服务编写 Magpie 侧客户端，替换现有不匹配的旧客户端。

---

## 一、服务端 API 总览 (magpie_srv)

```
┌──────────────────────────────────────────────────────────────┐
│  远程 GPU 服务器 (192.168.10.242, GPU 2)                       │
│                                                              │
│  SAM-HQ        :9003  ── FastAPI HTTP REST ── 无状态分割      │
│  FoundationPose :5555  ── ZMQ REQ/REP ──────── 有状态位姿估计 │
│  VLM (qwen3)   :12067 ── OpenAI HTTP API ──── 已有客户端       │
└──────────────────────────────────────────────────────────────┘
```

### 1.1 SAM-HQ API

| 端点 | 方法 | 说明 |
|------|------|------|
| `/segment` | POST | multipart/form-data: `image` (文件) + `bbox_xywh` (JSON string `[x,y,w,h]`) |
| `/health` | GET | 健康检查 |

**响应 (JSON)**:
```json
{"status": "ok", "mask": "<base64 png>", "mask_shape": [h, w]}
{"status": "error", "error": "..."}
```

### 1.2 FoundationPose API (ZMQ REQ/REP, port 5555)

所有消息为单帧 JSON string。

| cmd | 作用 | 会话 | 关键参数 |
|-----|------|------|---------|
| `ping` | 健康检查 | 无 | - |
| `register` | 首帧注册 | 新建 session | `session_id`, `mesh_path`, `K`, `rgb`, `depth`, `mask` |
| `track_one` | 逐帧跟踪 | 已有 session | `session_id`, `rgb`, `depth`, `K`, `init_pose`(可选) |
| `track_seq` | 带丢失检测的跟踪 | 已有 session | 同上 + `mask`(可选)，返回 `quality`/`lost`/`reason` |
| `reset` | 清除会话 | 清除 session | `session_id` |
| `preload_mesh` | 预加载 mesh | 无 | `mesh_path` |

**数据编码约定**:
- `rgb`: JPEG编码 → base64 string
- `depth`: uint16 mm raw bytes → base64 string; 需同时传 `depth_h`, `depth_w`
- `mask`: PNG binary (0/255) → base64 string
- `K`: 3x3 float → JSON nested list `[[fx,0,cx],[0,fy,cy],[0,0,1]]`
- `pose`: 4x4 float → JSON nested list `[[r11,r12,r13,tx],[...],[...],[0,0,0,1]]`

---

## 二、Magpie 侧客户端设计

### 2.1 SAM-HQ HTTP Client

**文件**: `foundationpose_pkg/foundationpose_pkg/samhq_client.py`

```python
class SamHqClient:
    """SAM-HQ 分割服务 HTTP 客户端。"""
    
    def __init__(self, base_url: str = "http://192.168.10.242:9003", timeout: float = 10.0)
    
    def health(self) -> bool
    def segment(self, image: np.ndarray, bbox_xywh: list[float]) -> np.ndarray
        """输入 BGR 图像 + [x,y,w,h] bbox，返回 [H,W] uint8 mask (0/1)。"""
```

特点：
- 基于 `requests` 库（Magpie 已有依赖）
- 图像编码为 JPEG bytes 通过 multipart/form-data 上传
- mask 解码：base64 → PNG bytes → PIL → numpy (0/1)
- 10秒超时 + 异常重试

### 2.2 FoundationPose ZMQ REQ/REP Client

**文件**: `foundationpose_pkg/foundationpose_pkg/fp_client.py`

```python
class FoundationPoseClient:
    """FoundationPose ZMQ REQ/REP 客户端（匹配 magpie_srv API）。"""
    
    def __init__(self, address: str = "tcp://192.168.10.242:5555", timeout_ms: int = 15000)
    
    # 命令
    def ping(self) -> bool
    def register(self, session_id: str, mesh_path: str, K: np.ndarray,
                 rgb: np.ndarray, depth_mm: np.ndarray, mask: np.ndarray) -> np.ndarray
    def track_one(self, session_id: str, K: np.ndarray, rgb: np.ndarray,
                  depth_mm: np.ndarray, init_pose: np.ndarray = None) -> np.ndarray
    def track_seq(self, session_id: str, K: np.ndarray, rgb: np.ndarray,
                  depth_mm: np.ndarray, mask: np.ndarray = None) -> dict
    def reset(self, session_id: str) -> bool
    def preload_mesh(self, mesh_path: str) -> bool
```

编码器:
- `rgb` BGR uint8 → JPEG → base64
- `depth_mm` uint16 → raw bytes → base64
- `mask` uint8 (0/1) → 0/255 → PNG → base64
- `K` 3x3 float64 → nested list
- `pose` 4x4 float64 → nested list

超时处理:
- `register`: 默认 15000ms (注册耗时较长)
- `track_one`/`track_seq`: 默认 5000ms
- 无 LINGER，立即丢弃未发送的消息

---

## 三、与现有 Magpie 模块的关系

| 模块 | 处理方式 |
|------|---------|
| `remote_foundation_pose_client.py` | **废弃** — 协议不匹配 (init/update/release → register/track_one) |
| `foundation_pose_bridge.py` | **废弃** — 双通道 PUSH/SUB → 单通道 REQ/REP |
| `foundation_pose_node.py` | **重写** — 使用新 fp_client + 新增 samhq_client 调用 |
| `wsh_fdt_client/` | **不动** — 独立脚本，不影响 |

---

## 四、数据链路

```
首帧注册（每物体一次）:
  VLM → bbox [x,y,w,h]
    → SamHqClient.segment(rgb, bbox) → mask
      → FoundationPoseClient.register(sid, mesh, K, rgb, depth, mask) → init_pose
        → KF initiate + Cutie initialize

逐帧跟踪:
  Cutie → bbox + health
    → FoundationPoseClient.track_one(sid, K, rgb, depth) → pose_6d
      → KF predict/update → Planner → UR5

丢失重注册:
  track_one 连续失败 N 帧 or Cutie health=false
    → FoundationPoseClient.reset(sid) → 重新走首帧流程
```

---

## 五、文件清单

| 文件 | 操作 | 说明 |
|------|------|------|
| `docs/design/foundationpose_samhq_integration.md` | **新增** | 本文档 |
| `foundationpose_pkg/foundationpose_pkg/fp_client.py` | **新增** | ZMQ REQ/REP 客户端，匹配 magpie_srv API |
| `foundationpose_pkg/foundationpose_pkg/samhq_client.py` | **新增** | HTTP 客户端，匹配 magpie_srv SAM-HQ API |
| `foundationpose_pkg/foundationpose_pkg/remote_foundation_pose_client.py` | **标记废弃** | 旧 REQ/REP 客户端 (init/update 协议) |
| `foundationpose_pkg/foundationpose_pkg/foundation_pose_bridge.py` | **标记废弃** | 旧 PUSH/SUB 协议 |
| `foundationpose_pkg/foundationpose_pkg/foundation_pose_node.py` | **重写(后)** | 使用新客户端 |

---

## 六、测试方法

### 6.1 FP Client 测试 (独立脚本)

```bash
python3 -c "
from foundationpose_pkg.fp_client import FoundationPoseClient
c = FoundationPoseClient('tcp://192.168.10.242:5555')
print(c.ping())
c.close()
"
```

### 6.2 SAM-HQ Client 测试

```bash
python3 -c "
from foundationpose_pkg.samhq_client import SamHqClient
c = SamHqClient('http://192.168.10.242:9003')
print(c.health())
"
```

### 6.3 端到端

```bash
ros2 launch foundationpose_pkg foundation_pose.launch.py
ros2 topic echo /foundation_pose/pose
```

---

## 七、错误处理

| 场景 | 处理 |
|------|------|
| ZMQ 连接超时 | `zmq.error.Again` → 抛 `TimeoutError` |
| HTTP 超时 | `requests.Timeout` → 抛 `TimeoutError` |
| 服务端返回 error | 解析 `{"status":"error","error":"..."}` → 抛 `ServiceError(msg)` |
| ZMQ 断连 | 下次请求自动重连（REQ socket 特性） |
| 编码失败 | 抛 `ValueError` |
