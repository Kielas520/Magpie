# FoundationPose C++ — ZMQ 推理服务

## 项目概述

基于 [foundationpose_cpp](https://github.com/zz990099/foundationpose_cpp)（TensorRT + C++ 部署），包装成 ZMQ 异步推理服务。支持**自动 SAM3 分割 → Hunyuan3D mesh 生成 → FoundationPose 6D 位姿估计**的全自动 pipeline。

---

## 整体架构

```
┌──────────────────────────────────────────────────────────────────┐
│                        客户端 (Python)                           │
│  T1: 相机采集 (RGB-D) → queue                                   │
│  T2: ZMQ PUSH 推流 (非阻塞)                                      │
│  T3: ZMQ SUB 收结果 + 3D bbox 可视化                             │
└──────────────────────────┬───────────────────────────────────────┘
                           │ PUSH (5555)        PUB (5556)
                           ▼                    ▲
┌──────────────────────────────────────────────────────────────────┐
│                FoundationPose ZMQ Server (C++, Docker)           │
│                                                                  │
│  Thread 1 (RX): ZMQ PULL recv, 只保留最新帧 (double-buffer slot) │
│  Thread 2 (Inference): 取 slot → 解码 → 推理 → PUB               │
│                                                                  │
│  外部桥接 (popen):                                               │
│    sam3_bridge.py      → SAM3 API (:18080)  分割                │
│    hunyuan3d_bridge.py → Hunyuan3D API (:18081) 3D 生成         │
│    trimesh (Python)    → GLB→OBJ 转换 + 法线计算 + 深度缩放      │
└──────────────────────────────────────────────────────────────────┘
```

---

## ZMQ 协议

### PUSH/PULL (tcp://*:5555) — 客户端 → 服务端

| Part | 内容 | 说明 |
|------|------|------|
| 0 | frame_id | 帧标识，如 `"frame_000001"` |
| 1 | meta JSON | 见下方字段表 |
| 2 | RGB bytes | JPEG 编码 |
| 3 | Depth bytes | raw uint16 mm (`depth_raw=true`) |
| 4 | Mask bytes | (Register 可选) PNG 编码的掩码 |

meta 字段:

| 字段 | 类型 | 必填 | 说明 |
|------|------|------|------|
| `type` | string | ✅ | `"register"` / `"track"` / `"reset"` |
| `object` | string | ✅ | 物体名称，决定 mesh/mask 路径和 SAM3 text_prompt |
| `K` | float[3][3] | ✅ | 相机内参矩阵 |
| `refine_itr` | int | ❌ | 细化迭代次数 (默认 1) |
| `depth_raw` | bool | ❌ | 默认 true (raw uint16 mm) |
| `depth_h`, `depth_w` | int | ❌ | raw depth 时的 H/W |
| `mask_path` | string | ❌ | 显式指定 mask 文件路径 (跳过 SAM3) |

### PUB/SUB (tcp://*:5556) — 服务端 → 客户端

| Part | 内容 |
|------|------|
| 0 | frame_id |
| 1 | JSON: `{"status":"ok\|error","type":"register\|track","pose":[...],"draw_pose":[...],"object_dims":[...],"proc_ms":...}` |

---

## Register 完整 Pipeline

```
Register 请求 (RGB + depth + object="keyboard")
  │
  ├─ 1. SAM3 分割 (每次都跑, 生成最新 mask)
  │     bridge: sam3_bridge.py → POST :18080/segment
  │     输入: RGB JPEG, text_prompt=object name
  │     输出: {mask_dir}/{object}/mask.png          — 二值掩码
  │           {mask_dir}/{object}/masked_rgba.png   — 透明背景抠图
  │     Mask 加载优先级: mask_path(显式) > SAM3(实时) > 缓存mask > ZMQ嵌入
  │
  ├─ 2. 深度尺寸计算 (ComputeRealDims)
  │     用 mask × depth × K 反投影到 3D
  │     → 深度聚类: ±15% median z 过滤背景/桌面
  │     → p5-p95 百分位: 二次剔除边缘噪声
  │     → 得到真实物体尺寸 (W,H,D) 米, 存入 g_object_real_dims
  │
  ├─ 3. Mesh 准备 (EnsureMeshExists)
  │     ├─ 缓存命中 (mesh.glb 存在):
  │     │   ├─ 检查 mesh.obj 是否存在
  │     │   ├─ 如果有 real_dims → 强制重转 OBJ (应用深度缩放)
  │     │   └─ 加载 mesh.obj
  │     │
  │     └─ 缓存未命中:
  │         ├─ Hunyuan3D 生成 (hunyuan3d_bridge.py → POST :18081/generate)
  │         │   输入: masked_rgba.png, 输出: mesh.glb (~5MB, 含内嵌 base64 贴图)
  │         │   使用同步 /generate 接口 (model_worker 忽略 texture 参数)
  │         │
  │         ├─ GLB → OBJ 转换 (ConvertGlbToObj)
  │         │   - trimesh 加载 GLB → 提取第一个 Trimesh geometry
  │         │   - 保留 UV 坐标 (vt) — assimp 构造函数要求 mTextureCoords[0] 非空
  │         │   - 保留纹理引用 (mtllib/usemtl+PBR_Material.png) — 提升 track 精度
  │         │   - 手动计算顶点法线 (vn): 叉积算面法线 → 按顶点累加求平均
  │         │   - 深度缩放: mesh_diam 与 real_diam 差 >2x 时自动缩放到真实尺寸
  │         │
  │         └─ 加载 mesh.obj
  │
  ├─ 4. K 变化检查 → 重建 FoundationPose 模型 (RebuildModelIfNeeded)
  │
  └─ 5. Register (DoRegister)
       FoundationPose::Register(rgb, depth, mask, object, pose)
       存储 per-object 状态: g_object_states[object] = {registered, last_pose, last_frame_id}
       发布: pose + draw_pose + object_dims + proc_ms
```

### Track 流程

```
Track 请求 (RGB + depth + object, 无需 mask)
  │
  ├─ 从 g_object_states[object].last_pose 取上一帧位姿作为 hyp_pose
  ├─ FoundationPose::Track(rgb, depth, hyp_pose, object, out_pose)
  ├─ 更新 g_object_states[object].last_pose = out_pose
  └─ 发布结果
```

---

## 关键组件详解

### zmq_server.cpp (主服务端, ~900 行)

**数据结构:**

| 组件 | 说明 |
|------|------|
| `FrameSlot` | lock-free double-buffer: RX 写入 → swap → Inference 读取 |
| `ObjectState` | per-object 追踪状态: `{registered, last_pose, last_frame_id}` |
| `ServerConfig` | 全局配置 (引擎路径, 端口, 外部 API URL 等) |

**核心函数:**

| 函数 | 说明 |
|------|------|
| `ComputeRealDims(mask, depth, K)` | 深度聚类 (±15% median z) + p5-p95 百分位 → 真实物体尺寸 |
| `EnsureMeshExists(object, real_dims)` | 缓存检查 / Hunyuan3D 生成 / GLB→OBJ 转换调度 |
| `ConvertGlbToObj(glb, obj, real_dims)` | Python 脚本: trimesh 转换 + 法线 + 纹理保留 + 深度缩放 |
| `LoadObjectMesh(object)` | assimp 加载 OBJ (优先 .obj, fallback .glb) |
| `LoadMask(meta, embedded, rgb)` | 四级 mask 获取: mask_path / SAM3 / 缓存 / ZMQ嵌入 |
| `DoRegister(meta, rgb, depth, mask)` | 位姿注册, 更新 per-object last_pose |
| `DoTrack(meta, rgb, depth, frame_id)` | 位姿跟踪, 用 last_pose 作为 hyp_pose |
| `RebuildModelIfNeeded(K)` | K 变化 > 1e-3 时重建 FoundationPose 模型 |
| `PoseToDrawPose(pose_mesh)` | mesh坐标系 → bbox坐标系 (画图用) |

**线程:**

| 线程 | 说明 |
|------|------|
| `RxThread` | PULL 收帧 → drain 队列只保留最新 → Publish 到 FrameSlot |
| `InferenceThread` | ConsumeLatest → JPEG/raw depth 解码 → 推理 → PUB |

### 桥接脚本

| 脚本 | 输入 | 输出 | 调用方式 |
|------|------|------|---------|
| `sam3_bridge.py` | RGB JPEG + text_prompt + output_dir | mask.png + masked_rgba.png | `popen("python3 ...")` |
| `hunyuan3d_bridge.py` | RGBA PNG + output_mesh_path | mesh.glb | `popen("python3 ...")` |

### GLB→OBJ 转换细节 (临时 Python 脚本)

1. `trimesh.load(glb)` → 提取第一个 geometry
2. 深度缩放: `if mesh_diam 与 real_diam 差 >2x: geom.vertices *= real_diam/mesh_diam`
3. 法线计算: `np.cross(边1, 边2)` → 归一化 → `np.add.at` 累加到顶点 → 归一化
4. `geom.export(obj)` → 导出 OBJ (含 UV + 法线 + MTL 纹理引用)
5. 纹理文件 `PBR_Material.png` 随 OBJ 一起保存在同目录

---

## 服务端 CLI 参数

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `--refiner-engine` | `.../refiner_hwc_dynamic_fp16.engine` | 细化网络 TRT engine |
| `--scorer-engine` | `.../scorer_hwc_dynamic_fp16.engine` | 打分网络 TRT engine |
| `--mesh` | `mustard:.../textured_simple.obj` | 初始 mesh (name:path, 服务启动需要) |
| `--mask-dir` | (空) | mask 中间产物: `{dir}/{object}/mask.png` |
| `--mesh-dir` | (空) | mesh 缓存: `{dir}/{object}/mesh.{glb,obj}` |
| `--sam3-url` | (空) | SAM3 API 地址, 如 `http://127.0.0.1:18080` |
| `--hunyuan3d-url` | (空) | Hunyuan3D API 地址 |
| `--mode` | `async` | `async` (PULL+PUB) / `sync` (REQ/REP) |
| `--bind` | `tcp://*:5555` | PULL/REP 绑定地址 |
| `--pub-bind` | `tcp://*:5556` | PUB 绑定地址 |

---

## 目录结构

```
{data_dir}/{object}/
├── mask.png           ← SAM3 分割输出 (二值掩码)
├── masked_rgba.png    ← SAM3 抠图 (透明背景, 喂给 Hunyuan3D)
├── mesh.glb           ← Hunyuan3D 生成 (缓存)
├── mesh.obj           ← GLB→OBJ 转换输出 (FoundationPose 用)
├── material.mtl       ← OBJ 材质引用
└── PBR_Material.png   ← 纹理贴图 (提升 track 精度)
```

---

## 性能

| 阶段 | 耗时 | 说明 |
|------|------|------|
| SAM3 分割 | ~500ms | 单张图, 含 HTTP 往返 |
| Hunyuan3D 生成 (首次) | ~2min | shape ~50s + texture ~70s (阻塞, 仅一次) |
| Hunyuan3D 生成 (缓存命中) | 跳过 | 直接加载已有 mesh |
| GLB→OBJ 转换 | ~3s | trimesh 加载 + 法线 + 缩放 (仅首次/real_dims变化时) |
| Register | ~600ms | 252 假设渲染+打分+5次细化 |
| Track | ~3ms | 单帧跟踪, 300+ fps |

---

## 部署流程

### Git 仓库结构

EasyDeployTool 已从 git submodule 改为**普通目录直接跟踪**，无需 `git submodule init/update`。

```bash
git clone http://175.178.46.12:8011/embodied_developer/foundation_pose.git
cd foundation_pose
# 无需 git submodule 操作，开箱即用
```

### 前置依赖服务

ZMQ Server 运行时依赖外部 API 服务（需要提前在宿主机启动）：

| 服务 | 端口 | 用途 |
|------|------|------|
| SAM3 Segmentation API | :18080 | 语义分割 (mask 生成) |
| Hunyuan3D Generation API | :18081 | 3D mesh 生成 (.glb) |

### Docker 镜像构建

#### Step 1: 构建基础镜像（TRT10 + CUDA + OpenCV）

```bash
cd foundation_pose/EasyDeployTool

# 交互式菜单选择
bash docker/easy_deploy_startup.sh
# → nvidia_gpu → trt10_u2204

# 或者直接构建
bash docker/build_docker.sh nvidia_gpu_trt10_u2204
```

**镜像**: `easy_deploy_base_dev:nvidia_gpu_tensorrt_trt10_u2204`（~8GB）

#### Step 2: 构建 FoundationPose 扩展镜像

```bash
# 在基础镜像上叠加 ZMQ + Python + Bridge 脚本
bash docker/build_docker.sh nvidia_gpu_foundationpose_u2204
```

**镜像**: `easy_deploy_base_dev:nvidia_gpu_foundationpose_trt10_u2204`（~9GB）

扩展内容：
- `libzmq3-dev`, `nlohmann-json3-dev` → ZMQ C++ 通信
- Python3 + `requests`, `Pillow`, `trimesh`, `numpy` → Bridge 脚本
- 预装 `zmq_bridge/` 到 `/workspace/zmq_bridge/`

#### Step 3: 进入容器

```bash
bash docker/into_docker.sh
```

### 模型准备

```bash
# 将 ONNX 模型放入 models/ 并转换
cd /workspace
bash tools/cvt_onnx2trt.bash
# 生成: models/refiner_hwc_dynamic_fp16.engine
#       models/scorer_hwc_dynamic_fp16.engine
```

### 编译 & 启动 ZMQ Server

#### 手动编译

```bash
cd /workspace
mkdir -p build && cd build
cmake .. -DENABLE_TENSORRT=ON
make -j$(nproc)
```

#### 一键启动

```bash
bash EasyDeployTool/docker/start_foundationpose.sh
```

自动完成 CMake 配置 → 编译 → 启动 ZMQ Server，监听：
- `tcp://*:5555` — PULL（收客户端帧）
- `tcp://*:5556` — PUB（发推理结果）

### 宿主机直接编译（无 Docker）

```bash
cd foundation_pose

# 依赖: CUDA 12.x + TensorRT 10.x + OpenCV + Eigen3 + ZMQ + assimp + CVCUDA
mkdir -p build && cd build
cmake .. -DENABLE_TENSORRT=ON
make -j$(nproc)

# 启动
./bin/foundationpose_zmq_server \
  --refiner-engine ../models/refiner_hwc_dynamic_fp16.engine \
  --scorer-engine ../models/scorer_hwc_dynamic_fp16.engine \
  --mesh-dir /tmp/fp_meshes \
  --mask-dir /tmp/fp_masks \
  --sam3-url http://127.0.0.1:18080 \
  --hunyuan3d-url http://127.0.0.1:18081 \
  --mode async
```

### 客户端调用

```python
import zmq, json, cv2, numpy as np

ctx = zmq.Context()
push = ctx.socket(zmq.PUSH)
push.connect("tcp://127.0.0.1:5555")

sub = ctx.socket(zmq.SUB)
sub.connect("tcp://127.0.0.1:5556")
sub.setsockopt(zmq.SUBSCRIBE, b"")

# 发送 Register 帧
meta = json.dumps({
    "type": "register",
    "object": "shoe",
    "K": [[fx,0,cx],[0,fy,cy],[0,0,1]],
})
push.send_multipart([b"frame_001", meta.encode(), jpeg_bytes, depth_raw])

# 收结果
topic, result_json = sub.recv_multipart()
print(json.loads(result_json))
```

### 目录结构（部署后）

```
foundation_pose/                      # Git 仓库根目录
├── EasyDeployTool/                   # 推理框架抽象层（直接跟踪，非 submodule）
│   ├── zmq_bridge/                   # [新增] Bridge 脚本
│   │   ├── sam3_bridge.py            #   SAM3 分割桥接
│   │   └── hunyuan3d_bridge.py       #   Hunyuan3D 生成桥接
│   └── docker/
│       ├── nvidia_gpu_tensorrt_trt10_u2204.dockerfile  # 基础镜像
│       ├── nvidia_gpu_foundationpose_u2204.dockerfile  # [新增] FP 扩展镜像
│       ├── build_docker.sh           # 构建脚本（已添加 foundationpose 变体）
│       └── start_foundationpose.sh   # [新增] 容器内一键启动
├── zmq_server/                       # ZMQ 推理服务
│   ├── zmq_server.cpp                # 主服务端 (~900行 C++)
│   ├── test_zmq_client.py            # 客户端测试脚本
│   └── CMakeLists.txt
├── detection_6d_foundationpose/      # FoundationPose 核心算法
├── models/                           # TRT 引擎文件 (.engine, .gitignore 忽略)
├── test_data/                        # 测试数据 (.gitignore 忽略大文件)
└── CLAUDE.md                         # 本文档
```

---

## 已知限制 & 设计决策

| # | 问题 | 方案 |
|---|------|------|
| 1 | K 变化时需要重建模型 | `RebuildModelIfNeeded()` 自动检测 K 变化 (diff > 1e-3) 后重建 |
| 2 | GLB 含内嵌 base64 贴图, assimp 解析崩溃 | 必须经 trimesh 转 OBJ; OBJ 外部引用 PNG 贴图 assimp 正常工作 |
| 3 | OBJ 必须有 UV + 法线 | `mTextureCoords[0]` 和 `mNormals` 为空时 assimp 构造抛异常; 手动计算法线 |
| 4 | Hunyuan3D `/status` 在 texture=False 时永远返回 "texturing" | 改用同步 `/generate` 接口, 纹理失败自动 fallback 白模 |
| 5 | 深度尺寸依赖 mask 质量 | 深度聚类 (±15% median z) + p5-p95 百分位 双重过滤抗噪声 |
| 6 | 保留纹理提升 track 精度 | OBJ 保留 `mtllib`/`usemtl` + `PBR_Material.png`, nvdiffrast 渲染更逼真 |
| 7 | Docker `--runtime nvidia` 不生效 | `build_docker.sh` 改为 `--gpus all` |
| 8 | `conda run` 吞日志 | `start_services.sh` 改用 conda 环境绝对路径 python |

---

## Bounding Box 分割方案 (待实现)

### 背景

当前 SAM3 只用 text prompt（object name）做分割。某些物体 text prompt 分割不准（如 "mouse" 可能检出键盘），影响 mask 质量 → ComputeRealDims 偏差 → mesh 缩放错。

SAM3 `Sam3Processor.add_geometric_prompt()` 原生支持 bounding box 输入，可作为 text 的补充或替代。

### API 确认

```python
# Sam3Processor.add_geometric_prompt(box, label, state)
# box:  [center_x, center_y, width, height] 归一化到 [0,1]
# label: True=正样本, False=负样本 (先不加负样本)
state = processor.add_geometric_prompt(state=state, box=[0.5, 0.4, 0.3, 0.2], label=True)
# 返回的 state 中 state["masks"] 即为 box 引导的分割结果
```

与 text prompt 的区别: `add_geometric_prompt` 不依赖 text encoder, 直接通过视觉特征 + box 位置定位物体, 对 text 描述困难的物体更鲁棒。

### 改动范围

| 文件 | 改动 | 影响 |
|------|------|------|
| `sam3/segmentation_server.py` | `/segment` 加 `box` 可选字段 | SAM3 服务端 |
| `zmq_server/sam3_bridge.py` | 加 `--box` 参数 | 桥接脚本 |
| `zmq_server/zmq_server.cpp` | LoadMask 检测 `meta["bbox"]`, 传递给 bridge | ZMQ 服务端 |

**ZMQ 协议不变** — 只在 meta JSON 里加可选字段, 向后兼容。

### 改动详情

#### 1. SAM3 segmentation_server.py

```python
class SegmentRequest(BaseModel):
    image: str           # base64 JPEG
    text_prompt: str     # 文字描述
    box: Optional[list]  # 新增: [cx, cy, w, h] 归一化 [0,1]
    confidence_threshold: float = 0.3

@app.post("/segment")
async def segment(request: SegmentRequest):
    # ... 解码 image ...
    state = processor.set_image(image)

    if request.box and len(request.box) == 4:
        # Box 模式: 先加 geometric prompt
        state = processor.add_geometric_prompt(
            state=state, box=request.box, label=True
        )
    else:
        # Text 模式: 原逻辑
        state = processor.set_text_prompt(state=state, prompt=request.text_prompt)

    # ... 后续 mask 提取逻辑不变 ...
```

**关键**: 即使传了 box, 也可以同时跑 text 做 fallback。但简单起见先用 box-only — 有 box 就用 box, 没 box 就 text。

#### 2. sam3_bridge.py

```python
Usage: python3 sam3_bridge.py <jpeg> <prompt> <output_dir> [sam3_url] [--box cx,cy,w,h]

新增参数:
  --box cx,cy,w,h    bounding box (normalized 0-1)

实现:
  if args.box:
      payload["box"] = [float(x) for x in args.box.split(",")]
  # payload 传给 POST /segment
```

#### 3. zmq_server.cpp (LoadMask)

```cpp
// LoadMask: 构建 SAM3 bridge 命令时检测 bbox
std::string bbox_arg = "";
if (meta.contains("bbox") && meta["bbox"].is_array() && meta["bbox"].size() == 4) {
    std::ostringstream oss;
    oss << " --box " << meta["bbox"][0].get<float>() << ","
        << meta["bbox"][1].get<float>() << ","
        << meta["bbox"][2].get<float>() << ","
        << meta["bbox"][3].get<float>();
    bbox_arg = oss.str();
}
std::string cmd = "python3 /workspace/EasyDeployTool/zmq_bridge/sam3_bridge.py "
    + tmp_jpeg + " " + obj + " " + out_dir + " " + g_cfg.sam3_url + bbox_arg + " 2>&1";
```

### 客户端调用

```python
# 方式A: YOLO/检测器 → 2D bbox → 归一化
bbox_xyxy = [x1, y1, x2, y2]  # 像素坐标
cx = (x1 + x2) / 2 / W
cy = (y1 + y2) / 2 / H
w = (x2 - x1) / W
h = (y2 - y1) / H

meta = {
    "type": "register",
    "object": "mouse",
    "K": K.tolist(),
    "bbox": [cx, cy, w, h],  # 新增, 可选
}

# 方式B: 手动框选 → 同上
# 方式C: 不传 bbox → 退化为 text prompt (原逻辑)
```

### 优先级

```
有 bbox + 有 text_prompt → Box 模式 (更精准)
有 bbox + 无 text_prompt → Box 模式 (object name 作为 text)
无 bbox + 有 text_prompt → Text 模式 (原逻辑)
无 bbox + 无 text_prompt → 报错
```

### 不做的

- 负样本 box (先不支持, 保持简单)
- 多点 click prompt (box 够用了)
- Box + text 联合分割 (先 box-only)

