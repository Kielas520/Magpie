# FoundationPose C++ ZMQ 推理服务

基于 [foundationpose_cpp](https://github.com/zz990099/foundationpose_cpp) (TensorRT + C++ 部署)，包装为 ZMQ 异步推理服务。支持 SAM3 分割 → Hunyuan3D mesh 生成 → FoundationPose 6D 位姿估计的全自动 pipeline。

## 整体架构

```
客户端 (Python)
  T1: 相机采集 RGB-D → queue
  T2: ZMQ PUSH 推流 (非阻塞)
  T3: ZMQ SUB 收结果 + 3D bbox 可视化
         │ PUSH (5555)          PUB (5556)
         ▼                      ▲
FoundationPose ZMQ Server (C++, Docker)
  Thread 1 (RX): PULL recv → double-buffer slot (只保留最新帧)
  Thread 2 (Inference): 取 slot → 解码 → 推理 → PUB

外部桥接 (Python, popen):
  sam3_bridge.py      → SAM3 API (:18080) 分割
  hunyuan3d_bridge.py → Hunyuan3D API (:18081) 3D mesh 生成
  trimesh             → GLB→OBJ 转换 + 法线 + 深度缩放
```

## ZMQ 协议

### PUSH/PULL (tcp://*:5555) — 客户端 → 服务端

| Part | 内容 |
|------|------|
| 0 | frame_id (string) |
| 1 | meta JSON |
| 2 | RGB bytes (JPEG) |
| 3 | Depth bytes (raw uint16 mm) |
| 4 | Mask bytes — 可选, PNG 编码掩码 |

meta 字段:

| 字段 | 类型 | 必填 | 说明 |
|------|------|------|------|
| `type` | string | ✓ | `"register"` / `"track"` / `"reset"` |
| `object` | string | ✓ | 物体名，决定 mesh/mask 路径和 SAM3 prompt |
| `K` | float[3][3] | ✓ | 相机内参矩阵 |
| `refine_itr` | int | — | 细化迭代数 (默认 1) |
| `depth_raw` | bool | — | 默认 true |
| `depth_h`, `depth_w` | int | — | raw depth 时的 H/W |
| `mask_path` | string | — | 显式指定 mask (跳过 SAM3) |
| `bbox` | float[4] | — | 可选: `[cx,cy,w,h]` 归一化 [0,1]，传给 SAM3 geometric prompt |

### PUB/SUB (tcp://*:5556) — 服务端 → 客户端

| Part | 内容 |
|------|------|
| 0 | frame_id |
| 1 | JSON: `{"status":"ok|error","type":"register|track","pose":[...],"draw_pose":[...],"object_dims":[...],"proc_ms":...}` |

## Register Pipeline

```
Register 请求 (RGB + depth + object)
  │
  ├─ 1. SAM3 分割 → mask.png + masked_rgba.png
  │      Mask 优先级: mask_path(显式) > SAM3 > 缓存mask > ZMQ嵌入
  │
  ├─ 2. ComputeRealDims: mask × depth × K 反投影 → 深度聚类(±15% median) + p5-p95 百分位 → 物体尺寸(W,H,D)
  │
  ├─ 3. EnsureMeshExists:
  │     ├─ 缓存命中: GLB 已存在 → 如有 real_dims 变化则重转 OBJ
  │     └─ 缓存未命中: Hunyuan3D 生成 mesh.glb → trimesh GLB→OBJ (法线+纹理+深度缩放)
  │
  ├─ 4. K 变化检查 (>1e-3 则重建 FoundationPose 模型)
  │
  └─ 5. DoRegister: FoundationPose::Register(rgb, depth, mask, object, pose)
```

### Track 流程

```
Track 请求 (RGB + depth + object, 无需 mask)
  → 从 g_object_states[object].last_pose 取 hyp_pose
  → FoundationPose::Track(rgb, depth, hyp_pose, object, out_pose)  (~3ms, 300+ fps)
  → 更新 last_pose → PUB 结果
```

## 性能

| 阶段 | 耗时 | 说明 |
|------|------|------|
| SAM3 分割 | ~500ms | 含 HTTP 往返 |
| Hunyuan3D (首次) | ~2min | shape~50s + texture~70s, 仅一次 |
| Hunyuan3D (缓存命中) | 跳过 | 直接加载已有 mesh |
| GLB→OBJ 转换 | ~3s | 仅首次 / real_dims 变化时 |
| Register | ~600ms | 252 假设渲染+打分+5次细化 |
| Track | ~3ms | 300+ fps |

## 部署

### 前置服务

| 服务 | 端口 | 用途 |
|------|------|------|
| SAM3 Segmentation API | :18080 | 语义分割 |
| Hunyuan3D Generation API | :18081 | 3D mesh 生成 |

### Docker 构建

```bash
git clone http://175.178.46.12:8011/embodied_developer/foundation_pose.git
cd foundation_pose/EasyDeployTool

# Step 1: 基础镜像 (TRT10 + CUDA + OpenCV)
bash docker/build_docker.sh nvidia_gpu_trt10_u2204

# Step 2: 扩展镜像 (ZMQ + Python + Bridge 脚本)
bash docker/build_docker.sh nvidia_gpu_foundationpose_u2204

# Step 3: 进入容器
bash docker/into_docker.sh
```

### 模型准备

```bash
cd /workspace
bash tools/cvt_onnx2trt.bash
# → models/refiner_hwc_dynamic_fp16.engine
# → models/scorer_hwc_dynamic_fp16.engine
```

### 编译 & 启动

```bash
bash EasyDeployTool/docker/start_foundationpose.sh
# 自动 CMake → 编译 → 启动 ZMQ Server
# 监听: PULL tcp://*:5555, PUB tcp://*:5556
```

### 宿主机直接编译 (无 Docker)

```bash
cd foundation_pose && mkdir -p build && cd build
cmake .. -DENABLE_TENSORRT=ON && make -j$(nproc)

./bin/foundationpose_zmq_server \
  --refiner-engine ../models/refiner_hwc_dynamic_fp16.engine \
  --scorer-engine ../models/scorer_hwc_dynamic_fp16.engine \
  --mesh-dir /tmp/fp_meshes --mask-dir /tmp/fp_masks \
  --sam3-url http://127.0.0.1:18080 \
  --hunyuan3d-url http://127.0.0.1:18081 \
  --mode async
```

## 客户端调用

```python
import zmq, json

ctx = zmq.Context()
push = ctx.socket(zmq.PUSH)
push.connect("tcp://127.0.0.1:5555")
sub = ctx.socket(zmq.SUB)
sub.connect("tcp://127.0.0.1:5556")
sub.setsockopt(zmq.SUBSCRIBE, b"")

meta = json.dumps({
    "type": "register",
    "object": "shoe",
    "K": [[fx,0,cx],[0,fy,cy],[0,0,1]],
})
push.send_multipart([b"frame_001", meta.encode(), jpeg_bytes, depth_raw])
topic, result_json = sub.recv_multipart()
print(json.loads(result_json))
```

## 目录结构

```
foundation_pose/
├── EasyDeployTool/
│   ├── zmq_bridge/
│   │   ├── sam3_bridge.py          # SAM3 分割桥接
│   │   └── hunyuan3d_bridge.py    # Hunyuan3D 生成桥接
│   └── docker/
│       ├── nvidia_gpu_tensorrt_trt10_u2204.dockerfile
│       ├── nvidia_gpu_foundationpose_u2204.dockerfile
│       ├── build_docker.sh
│       └── start_foundationpose.sh
├── zmq_server/
│   ├── zmq_server.cpp              # 主服务端 (~900行)
│   ├── test_zmq_client.py
│   └── CMakeLists.txt
├── detection_6d_foundationpose/    # 核心算法
├── models/                         # TRT engine 文件
└── test_data/
```

## 已知限制

| 问题 | 方案 |
|------|------|
| K 变化需重建模型 | `RebuildModelIfNeeded()` 自动检测 (diff >1e-3) |
| GLB 含内嵌 base64 贴图, assimp 崩溃 | 必须经 trimesh 转 OBJ (外部引用 PNG) |
| OBJ 必须有 UV + 法线 | 手动计算顶点法线 |
| Hunyuan3D 异步 /status 在 texture=False 时卡死 | 改用同步 `/generate` 接口 + fallback 白模 |
| 深度尺寸依赖 mask 质量 | 双重过滤: ±15% median z 聚类 + p5-p95 百分位 |
