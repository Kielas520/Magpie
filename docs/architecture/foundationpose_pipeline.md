# FoundationPose 6D 管线 (v3)

> 当前主流程架构。替代 v2 的 OSTrack + 深度投影方案。

## 概述

FoundationPose 6D 管线通过 Coordinator 节点整合四个子系统：SAM-HQ 分割、Hunyuan3D 网格生成、FoundationPose 6D 位姿估计、Cutie 2D 掩码跟踪。所有重计算（SAM-HQ、FP、Hunyuan3D）在 GPU 服务器 `192.168.10.242` 上运行，Magpie 本机通过 ZMQ/HTTP 远程调用。Cutie 在本机 GPU 运行，提供低延迟的掩码跟踪。

## 架构

```
┌─ Magpie 本机 ─────────────────────────────────────────────────────────┐
│                                                                        │
│  /foundation_pose/init (Service)                                       │
│       │                                                                │
│       ▼                                                                │
│  ┌─────────────────────────────────────────────────────┐              │
│  │  FoundationPoseCoordinator                           │              │
│  │                                                      │              │
│  │  session_by_name: Dict[str, ObjectSession]           │              │
│  │                                                      │              │
│  │  _init_callback():                                    │              │
│  │    1. SAM-HQ segment → mask (HTTP → 192.168.10.242)  │              │
│  │    2. Hunyuan3D generate → GLB mesh (HTTP)           │              │
│  │    3. glb_to_obj → OBJ + MTL + textures              │              │
│  │    4. FP register → initial 6D pose (ZMQ)            │              │
│  │    5. gravity_snap → align to world Z (optional)      │              │
│  │    6. Cutie initialize → start 2D mask tracking       │              │
│  │                                                      │              │
│  │  _tracking_loop() (per RGB frame):                    │              │
│  │    ├─ Cutie step → mask (30Hz, 本地GPU)               │              │
│  │    │   mask center + depth → /object_pose/cutie_pos  │              │
│  │    ├─ FP track_one (5Hz, 异步 ZMQ)                   │              │
│  │    │   6D pose → /object_pose/target                 │              │
│  │    └─ 发布 debug 图像                                 │              │
│  └──────────────────────┬──────────────────────────────┘              │
│                         │                                              │
│        ┌────────────────┼────────────────┐                            │
│        ▼                ▼                ▼                            │
│  cutie_pos         /target           Kalman                          │
│  (Cutie 3D)       (FP 6D)         Predictor                         │
│                                       │                              │
│                                  /predicted                          │
│                                       │                              │
│                                  GlobalPlanner                       │
│                                       │                              │
│                                  /arm_cmd                            │
│                                       ▼                              │
│                                  UR5 RTDE                             │
└──────────────────────────────────────────────────────────────────────┘

┌─ GPU 服务器 192.168.10.242 ──────────────────────────────────────────┐
│                                                                        │
│  SAM-HQ (HTTP :9003)          → /segment → mask (PNG base64)          │
│  FoundationPose (ZMQ :5555)   → ping / register / track_one / reset   │
│  Hunyuan3D Internal (:18083) → /generate → GLB mesh                  │
│  Hunyuan3D Wrapper (:18081)  → /generate → 封装的 GLB + 进度         │
│                                                                        │
└──────────────────────────────────────────────────────────────────────┘
```

## 首帧管线流程

```
_init_callback(object_names, bboxes_xywh)
  │
  │  对每个物体 (name, bbox):
  │
  ├─ 1. SAM-HQ HTTP /segment
  │     输入: bbox [x,y,w,h] + RGB_bytes
  │     输出: mask (PNG, base64)
  │     等待: ~1-2s
  │
  ├─ 2. 检查 mesh 缓存
  │     glb_utils.is_cached(name) → True: 跳过生成
  │
  ├─ 3. Hunyuan3D HTTP /generate (仅首次)
  │     输入: RGBA PNG (RGB × mask) + name
  │     输出: GLB bytes
  │     等待: ~120s (首次) / 秒级 (缓存命中)
  │
  ├─ 4. Mesh 缓存 & 处理
  │     glb_utils.save(name, glb_bytes)
  │     glb_utils.glb_to_obj(glb_path) → OBJ + MTL + textures
  │     glb_utils.estimate_size(vertices) → dimensions
  │     glb_utils.scale_mesh(obj_path, target_size)
  │
  ├─ 5. FP ZMQ register
  │     输入: mesh_path + K + rgb_jpeg + mask_png + bbox
  │     输出: 4×4 pose matrix
  │     等待: ~5-30s (取决于 register_iterations)
  │
  ├─ 6. gravity_snap (可选, 默认开启)
  │     找到 mesh 中与 Z 轴最近的轴 → snap 到 (0,0,1)
  │     修正无纹理物体的 scorer 倾向偏移 (如 22°→0°)
  │     仅当偏离 < gravity_snap_threshold_deg (30°) 时执行
  │
  ├─ 7. 发布初始位姿
  │     /object_pose/target: 6D pose (camera 系)
  │     dimensions 填入 ObjectPose.msg
  │
  ├─ 8. Cutie init
  │     cutie_engine.initialize(rgb, mask, object_name)
  │     单例模型，多物体共享
  │
  └─ 9. session.active = True → 进入跟踪循环
```

## 跟踪循环详解

```
主循环: 相机每帧到达 (30Hz)

  for each active session:
  │
  ├─ Cutie step (每帧)
  │     mask = cutie_engine.step(rgb, session)
  │     mask 中心像素 + depth → 3D XYZ (camera 系)
  │     → /object_pose/cutie_pos (ObjectPoseArray)
  │     Cutie 推理在 GPU 执行，耗时 ~7-15ms
  │
  ├─ FP track_one (每 fp_interval 秒 ~5Hz)
  │     if time_since_last_fp >= fp_interval:
  │       fp_client.track_one(session)
  │       异步发送，不阻塞 Cutie
  │       FP 结果到达时:
  │         → 更新 /object_pose/target (6D, camera 系)
  │         → 检查 tracking_ok 标志
  │         → tracking_ok=false 连续 N 帧 → 触发 re-register
  │
  └─ Debug 发布
        /foundation_pose/debug_mask: mask 轮廓叠加原图
        /foundation_pose/debug_fp_bbox: FP 3D bbox 投影到图像
```

## Cutie VS 引擎

- **模型**: Cutie (CVPR 2024), 基于 ResNet-50 backbone + Transformer memory
- **推理**: `cutie_engine.py` 封装，单例模型（所有物体共享）
- **输入**: RGB (BGR→RGB) + 初始 mask
- **输出**: 每帧二分 mask (物体/背景)
- **分辨率**: `cutie_max_internal_size` 控制内部分辨率 (默认 480，-1=原生)
- **VRAM**: ~6GB (480) / ~12GB (原生 1080P)
- **权重**: 下载到 `foundationpose_pkg/models/cutie/`

## 客户端模块

### FP Client (`fp_client.py`)
- ZMQ REQ/REP 同步客户端，端口 5555
- 命令: `ping`, `register`, `track_one`, `track_seq`, `reset`
- 返回: `{"status": "ok"/"error", "pose": [...], "proc_ms": ...}` (JSON)
- 超时: `fp_register_timeout_ms` (默认 60000ms)

### SAM-HQ Client (`samhq_client.py`)
- HTTP POST `/segment`，端口 9003
- 输入: bbox [x,y,w,h] + JPEG bytes
- 返回: PNG mask (base64 编码)

### Hunyuan3D Client (`hunyuan3d_client.py`)
- HTTP POST `/generate`，Wrapper 端口 18081
- 输入: RGBA PNG (multipart/form-data)
- 输出: GLB bytes
- 支持异步轮询: 提交 → 轮询进度 → 下载结果
- 超时: `hunyuan3d_timeout` (默认 180s)

### GLB Utils (`glb_utils.py`)
- Mesh 缓存: `get_cache_path(name)` → `meshes/{name_hash}.glb`
- 内容哈希去重: MD5(GLB bytes)，同内容不重复保存
- GLB→OBJ 转换: 使用 trimesh 导出 OBJ + MTL + textures
- 尺寸估算: 从 mesh bounding box 计算 real-world dimensions
- Mesh 缩放: 将 mesh 缩放到参考尺寸（如 0.1m）

## Kalman 15D 双源融合

### 状态向量
```
[x, vx, y, vy, z, vz, roll, vroll, pitch, vpitch, yaw, vyaw, offset_x, offset_y, offset_z]
```

- 前 12 维: 位置 + 速度 + 姿态 (RPY) + 角速度 → 标准 CV 模型
- 后 3 维: **offset** 学习 Cutie 表面点 (mask 中心) 与 FP 坐标系原点之间的偏差

### 双测量源
1. **FP 6D** (`update_6d`): 完整位姿更新，~5Hz
2. **Cutie 3D** (`update_xyz`): 仅位置更新，~30Hz，Z 噪声更大

### 噪声参数
| 参数 | 默认 | 说明 |
|------|------|------|
| `r_cutie_xy` | 0.003 | Cutie XY 测量噪声 (m²) |
| `r_cutie_z` | 0.03 | Cutie Z 测量噪声 (m²) — 深度不准时加大 |
| `q_offset` | 1e-6 | offset 偏差学习率 — 越小越坚持旧值 |

### 坐标系
- 滤波在 `camera_frame` (默认 `rgb_camera_link`) 执行
- 输出 TF: `camera_frame` → `object_predicted_frame` (base_link 系)

## GlobalPlanner 6D 抓取

### 动态抓取轴 (`axis_align.py`)
- 输入: 物体 6D 位姿 (predicted), dimensions
- 输出: approach axis (物体坐标系中的抓取方向)
- 算法: 计算物体局部坐标轴 → 在候选轴中选择最优抓取轴 → 构建 EE grip pose

### 抓取可行性 (`grasp_feasibility.py`)
- 检查: 物体最小横截面是否 < `gripper_width` (默认 0.14m)
- 流程: 物体尺寸 → 沿 approach axis 投影 → 找最短截面边 → 与夹爪开口比较
- TCP yaw 限幅: 自动选择最近的 180° 翻转

### 关键参数
| 参数 | 默认 | 说明 |
|------|------|------|
| `use_dynamic_orientation` | true | 是否用物体 6D 朝向动态计算 EE 姿态 |
| `local_approach_z` | 0.28 | 沿 approach axis 的悬停高度 (m) |
| `local_approach_x/y` | 0.0 | 侧向偏移 (m) |
| `grip_depth` | 0.08 | 沿 approach axis 的下探深度 (m) |
| `gripper_width` | 0.14 | Robotiq 2F-140 最大开口 (m) |

## 启动

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash

# 一键启动
ros2 launch foundationpose_pkg foundation_pose.launch.py \
  fp_address:=tcp://192.168.10.242:5555 \
  samhq_url:=http://192.168.10.242:9003 \
  hunyuan3d_url:=http://192.168.10.242:18081 \
  camera_frame:=rgb_camera_link

# 有 SSH 隧道时
ros2 launch foundationpose_pkg foundation_pose.launch.py \
  fp_address:=tcp://192.168.10.242:5555 \
  samhq_url:=http://127.0.0.1:9004 \
  hunyuan3d_url:=http://127.0.0.1:18081 \
  camera_frame:=rgb_camera_link

# 手动触发
ros2 service call /vlm/task_command magpie_interfaces/srv/VlmCommand \
  "{command: '把杯子放到篮子里'}"
```

## 与 v2 的区别

| 维度 | v2 (OSTrack) | v3 (FoundationPose) |
|------|-------------|---------------------|
| 跟踪 | OSTrack-256 bbox (2D) | Cutie mask (2D) |
| 位姿 | 深度投影 XYZ (3-DoF) | FoundationPose 6-DoF |
| 朝向 | 固定 EE 朝下 | 动态物体朝向 |
| Kalman | 6D CV (位置+速度) | 15D EKF (位置+姿态+offset) |
| 测量 | 单源 (深度) | 双源 (FP 6D + Cutie 3D) |
| 远程服务 | 无 | GPU 服务器 (4 服务) |
| 初始化 | VLM bbox → OSTrack | VLM bbox → SAM-HQ → Hunyuan3D → FP → Cutie |
| 抓取轴 | 世界 Z 轴固定 | 物体局部轴动态 |
| VRAM | 低 (~2GB) | 高 (~10GB+) |

## 退役节点 (v2)

以下节点在 v3 管线中不使用，但保留代码用于回退:
- `local_tracking_node` (OSTrack 跟踪)
- `object_pose_node` (深度投影 3D 位姿)

## 已知问题

- ZMQ REQ/REP 协议: FP 服务端可能升级为 PUSH/SUB 异步协议，当前 `fp_client.py` 需同步跟进
- 废弃代码: `foundation_pose_bridge.py` (PUSH/SUB) 和 `remote_foundation_pose_client.py` (旧 REQ/REP) 协议不匹配
- Hunyuan3D 缓存: 首次生成 ~2min，不同物体名但相同网格内容也会重新生成（需基于内容的去重）
- SAM-HQ: 复杂场景下单 box prompt 可能分割不精确，需探索 multi-prompt 或 text prompt
