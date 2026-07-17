# foundationpose_pkg — FoundationPose 6D 管线包

> **状态**: 已实现（v3 主流程），通过 Coordinator 节点整合 FP + SAM-HQ + Hunyuan3D + Cutie
> **架构**: Coordinator 模式，VLM 通过 `/foundation_pose/init` 服务触发首帧管线

---

## 一、代码架构（实际实现）

### 1.1 文件清单

| 文件 | 状态 | 作用 |
|------|:---:|------|
| `foundation_pose_coordinator.py` | **主节点** | FoundationPose 管线协调器：SAM-HQ→Hunyuan3D→FP→Cutie |
| `cutie_engine.py` | **核心** | Cutie VOS 2D mask 跟踪引擎（单例，多物体共享） |
| `fp_client.py` | **核心** | FP ZMQ REQ/REP 客户端：ping/register/track_one/track_seq/reset |
| `samhq_client.py` | **核心** | SAM-HQ HTTP /segment 客户端 |
| `hunyuan3d_client.py` | **核心** | Hunyuan3D async 网格生成客户端 |
| `glb_utils.py` | **核心** | GLB mesh 缓存、内容去重、尺寸估算、缩放 |
| `foundation_pose_node.py` | 旧版 | Legacy ZMQ bridge 节点（REQ/REP） |
| `foundation_pose_bridge.py` | 废弃 | 已标记 deprecated 的 PUSH/SUB bridge |
| `remote_foundation_pose_client.py` | 废弃 | 旧版 REQ/REP 客户端 |
| `wsh_fdt_client/` | 独立脚本 | 独立 FP 测试脚本（非 ROS） |

### 1.2 远程服务器

```
┌─ GPU 服务器 192.168.10.242 ──────────────────────────────────┐
│                                                               │
│  FoundationPose ZMQ (:5555)  — REQ/REP                        │
│  SAM-HQ HTTP (:9003)         — /segment → mask                │
│  Hunyuan3D Internal (:18083) — /generate → GLB                │
│  Hunyuan3D Wrapper (:18081)  — /generate → 封装的 GLB + 进度  │
│  VLM vLLM (:12067)          — 复用 vlm_engine_pkg              │
│                                                               │
└───────────────────────────────────────────────────────────────┘
```

### 1.3 与 vlm_engine_pkg 的关系

Coordinator **不 import** vlm_engine_pkg 代码。VLM 集成通过 ROS 2 Service 松耦合:
- `vlm_engine_pkg/magpie_inference.py` 在 VLM 推理完成后调用 `/foundation_pose/init` 服务
- Coordinator 收到 init 请求后独立执行首帧管线
- 两个包之间的接口: `InitFoundationPose.srv` (定义在 `magpie_interfaces`)


---

## 二、Coordinator 节点架构 (实际实现)

### 2.1 ObjectSession 结构

```python
@dataclass
class ObjectSession:
    name: str                    # 物体名 (VLM 给的)
    bbox_xywh: List[int]         # VLM bbox
    active: bool                 # 是否已初始化完成
    mesh_path: Optional[str]     # 本地 OBJ mesh 路径
    dimensions: Optional[List[float]]  # [x, y, z] mesh 尺寸
    last_fp_pose: Optional[np.ndarray]  # 4×4 pose matrix
    last_fp_time: float          # 上次 FP track 时间
    cutie_id: Optional[int]      # Cutie 内部分配的 object ID
    frame_count: int             # 跟踪帧计数
```

### 2.2 生命周期

```
_init_callback(object_names, bboxes_xywh)
    │
    │ 为每个物体创建 ObjectSession:
    │
    ├── _do_samhq(session): SAM-HQ 分割 → mask
    ├── _do_hunyuan3d(session): 检查缓存 → 生成/加载 mesh
    ├── _do_glb_convert(session): GLB → OBJ + 缩放
    ├── _do_fp_warmup(session): Ping 轮询等待 FP 服务就绪 (最多 20 次, 间隔 3s)
    ├── _do_fp_register(session): FP register → 6D pose
    ├── _do_gravity_snap(session): 重力修正 (可选)
    ├── _do_cutie_init(session): Cutie 初始化
    └── session.active = True → 进入 _tracking_loop
```

### 2.3 关键参数

| 参数 | 默认 | 说明 |
|------|------|------|
| `camera_frame` | `rgb_camera_link` | 相机 frame_id |
| `fp_address` | `tcp://192.168.10.242:5555` | FP ZMQ 地址 |
| `samhq_url` | `http://192.168.10.242:9003` | SAM-HQ HTTP 地址 |
| `hunyuan3d_url` | `http://192.168.10.242:18081` | Hunyuan3D Wrapper 地址 |
| `fp_interval` | `0.2` | FP track_one 间隔 (s) |
| `fp_register_timeout_ms` | `60000` | Register 超时 (ms) |
| `hunyuan3d_timeout` | `180` | Mesh 生成超时 (s) |
| `cutie_max_internal_size` | `480` | Cutie 内部分辨率 |
| `gravity_snap` | `true` | 是否重力修正 |
| `gravity_snap_threshold_deg` | `30.0` | Snap 最大偏离角 |
| `fp_warmup_ping_retries` | `20` | 预热 ping 最大尝试次数 |
| `fp_warmup_ping_interval` | `3.0` | 预热 ping 间隔 (s) |

### 2.4 发布的 Topics

| 话题 | 类型 | 频率 | 说明 |
|------|------|------|------|
| `/object_pose/target` | `ObjectPoseArray` | ~5Hz | FP 6D 位姿 (camera 系) |
| `/object_pose/cutie_pos` | `ObjectPoseArray` | ~30Hz | Cutie 3D 位置 (camera 系) |
| `/foundation_pose/debug_mask` | `Image` | ~30Hz | Cutie mask 可视化 |
| `/foundation_pose/debug_fp_bbox` | `Image` | ~5Hz | FP 3D bbox 投影 |

### 2.5 提供的 Services

| 服务 | 说明 |
|------|------|
| `/foundation_pose/init` | VLM 触发: `{object_names: [...], bboxes_xywh: [[...], ...]}` |

### 2.6 已知问题

1. **ZMQ REQ/REP 协议**: 当前 `fp_client.py` 使用 REQ/REP 同步模式，服务端可能提供 PUSH/SUB 异步协议
2. **废弃代码**: `foundation_pose_bridge.py` (deprecated PUSH/SUB) 和 `remote_foundation_pose_client.py` (旧 REQ/REP)
3. **代码重复**: `wsh_fdt_client/remote_client.py` 与 `remote_foundation_pose_client.py` 功能重复
4. **无 VLM 跟踪质量评估**: CLAUDE.md 原始设计中描述的 VLM-based tracking quality check 未实现
5. **无自动重连**: ZMQ 断连后无 exponential backoff 重连机制
6. **FP 服务器预热问题**: FP 服务器启动后端口就绪但模型加载中，首帧 register 超时 → 已在 register 前增加 ping 轮询等待 (2026-07-10)
