# foundation_pose_coordinator: 首帧协调 + 跟踪循环

> 职责: 接收 VLM 的 bbox，协调 SAM-HQ + FP + Cutie 首帧管线，进入持续跟踪循环发布测量数据。
> 不做滤波融合、不做丢失裁决 — 那是 Kalman 和 GlobalPlanner 的事。

---

## 一、节点结构

```
foundationpose_pkg/
├── foundationpose_pkg/
│   ├── fp_client.py                    # (已有) FP ZMQ 客户端
│   ├── samhq_client.py                 # (已有) SAM-HQ HTTP 客户端
│   ├── hunyuan3d_client.py             # (新增) Hunyuan3D HTTP 客户端
│   ├── glb_utils.py                    # (新增) GLB→OBJ + rgba 生成
│   ├── cutie_engine.py                 # (新增) Cutie 模型封装
│   ├── foundation_pose_coordinator.py  # (新增) 主协调节点
├── meshes/                             # mesh 缓存 (.obj + 可选 .dims.json)
├── models/                             # Cutie 权重
├── config/
│   └── foundation_pose_coordinator.yaml
├── launch/
│   └── foundation_pose_coordinator.launch.py

```

## 二、ROS 接口

### 2.1 InitFoundationPose.srv

> 定义在 `magpie_interfaces/srv/` (不在 foundationpose_pkg 内部)

```srv
# 请求 (每个物体调用一次, 或批量调用)
sensor_msgs/Image frame            # 当前帧 RGB
sensor_msgs/Image depth            # 当前帧 depth (16UC1)
float64[9] K                       # 相机内参 3×3 展平
string[] object_names
float32[] bboxes_xywh              # [x1,y1,w1,h1, x2,y2,w2,h2, ...]
string[] mesh_paths                # 每个物体的mesh绝对路径
---
# 响应
bool success
float64[] init_poses               # 每个物体 4×4 pose 展平 (16 floats/物体)
string[] session_ids
string message
```

### 2.2 发布话题

| 话题 | 类型 | 频率 | 坐标系 |
|------|------|------|--------|
| `/object_pose/target` | `ObjectPoseArray` | ≤5Hz (FP 异步) | 相机系 |
| `/object_pose/cutie_pos` | `ObjectPoseArray` | 30Hz (相机帧) | 相机系 |

### 2.3 订阅话题

| 话题 | 类型 | 用途 |
|------|------|------|
| `/camera/color/image_raw` | `Image` | RGB |
| `/camera/depth/image_raw` | `Image` | Depth |
| `/camera/color/camera_info` | `CameraInfo` | 内参 K |

---

## 三、ObjectSession (内部数据结构)

```python
@dataclass
class ObjectSession:
    object_name: str
    session_id: str
    mesh_path: str
    fp_session_id: str              # FP ZMQ 用的 session_id
    cutie: CutieEngine              # 独立 InferenceCore
    cutie_last_mask: np.ndarray     # 最新一次 Cutie mask, 用于 re-register
    
    # FP 异步控制
    fp_pending: bool = False        # 上一帧 FP 请求未返回
    last_fp_fired: float = 0.0      # 上次发 FP 的时间
    last_fp_pose: np.ndarray = None # 最新 FP 位姿 (4×4)
    
    # 统计
    cutie_consecutive_valid: int = 0
```

---

## 四、首帧流程 (_init_callback)

```
_init_callback(request):

  for i in range(len(object_names)):
    obj_name = object_names[i]
    bbox_xywh = bboxes_xywh[i*4 : i*4+4]
    
    1. SAM-HQ:
       mask = samhq_client.segment(rgb, bbox_xywh)
       if mask无效: 标记failed, 跳过该物体, continue
    
    2. 生成 rgba + mesh:
       rgba_bytes = make_rgba(rgb, mask)          # 本地拼 RGBA PNG
       cache_key = md5(rgba_bytes)[:16]           # 内容哈希
       mesh_path = meshes_dir / f"{cache_key}.obj"
       
       if not mesh_path.exists():
         glb_bytes = hunyuan3d_client.generate(rgba_bytes)  # ~2min
         dims = glb_to_obj(glb_bytes, mesh_path)
       else:
         dims = trimesh.load(mesh_path).bounding_box.extents
    
    3. FP register:
       pose_4x4, _ = fp_client.register(
         session_id=uuid,
         mesh_path=str(mesh_path),               # 现在有 mesh 了
         K=K, rgb=rgb, depth_mm=depth_mm, mask=mask
       )
       if 失败: 标记failed, continue
    
    4. Cutie initialize:
       cutie = CutieEngine()
       cutie.initialize(rgb, mask)
       if 失败: 标记failed, continue
    
    5. 创建 ObjectSession (bbox_dims=dims), 加入 active_sessions
       记录 init_pose, session_id
    
  返回所有成功注册的 init_poses + session_ids
```

### 首帧耗时

```
SAM-HQ:      ~150ms  (远程 HTTP)
Hunyuan3D:   ~2min   (远程 HTTP, 首次; 缓存命中跳过)
GLB→OBJ:     ~1s     (本地 trimesh)
FP register: ~2s     (远程 ZMQ)
Cutie init:  ~200ms  (本地 GPU)

首次总计: ~2.5min/物体  缓存命中: ~2.5s/物体
```

### 首帧耗时分析

```
SAM-HQ:     ~150ms  (远程 HTTP)
FP register: ~2s    (首次, 远程 ZMQ)
Cutie init:  ~200ms (本地 GPU)

总计: ~2.5s/物体 (并行多个时只加 Cutie init 的时间)
```

---

## 五、跟踪循环 (_on_image_callback)

```python
_on_image_callback(rgb, depth):

  depth_mm = depth * 1000  # 如果有需要转换编码

  for sid, session in self._sessions.items():
    
    # ====== 1. Cutie 跟踪 (同步) ======
    mask = session.cutie.track(rgb)
    
    if mask 有效 (sum > min_pixels):
      session.cutie_last_mask = mask
      
      # 反投影
      P_cam = mask_to_camera_point(mask, depth_mm, K)
      
      # 发布
      msg = ObjectPoseArray()
      msg.header.stamp = rgb_timestamp  # 相机帧时间戳
      msg.header.frame_id = CAMERA_FRAME
      msg.objects.append(ObjectPose(
        item=obj_name,
        position=P_cam,
        orientation=(0,0,0,1)
      ))
      self._cutie_pub.publish(msg)
    
    # ====== 2. FP 跟踪 (异步, 防堆积) ======
    now = time.monotonic()
    if (not session.fp_pending and 
        now - session.last_fp_fired >= self.fp_interval):
      
      session.fp_pending = True
      session.last_fp_fired = now
      
      # 异步发 track_one, 结果在回调里处理
      self._fp_executor.submit(
        self._do_fp_track, session, rgb, depth_mm, K, rgb_timestamp
      )
```

### FP 异步处理

```python
def _do_fp_track(session, rgb, depth_mm, K, frame_ts):
    try:
      result = fp_client.track_one(
        session_id=session.fp_session_id,
        K=K, rgb=rgb, depth_mm=depth_mm
      )
    except Exception:
      session.fp_pending = False
      return
    
    session.fp_pending = False
    session.last_fp_pose = result
    
    # 发布
    msg = ObjectPoseArray()
    msg.header.stamp = frame_ts           # 用原始相机帧时间戳
    msg.header.frame_id = CAMERA_FRAME
    msg.objects.append(ObjectPose(
      item=obj_name,
      position=result[:3, 3],
      orientation=rotmat_to_quat(result[:3, :3])
    ))
    self._target_pub.publish(msg)
```

### FP 内部丢失时 re-register

```python
# track_seq 返回 lost=True 时:
def _do_fp_re_register(session, rgb, depth_mm, K):
    """原地重注册，不惊动VLM，不调SAM-HQ。"""

    # 1. 重置session
    fp_client.reset(session.fp_session_id)
    session.fp_session_id = new_uuid()
    
    # 2. 用 Cutie 当前 mask 直接 register
    try:
      new_pose = fp_client.register(
        session_id=session.fp_session_id,
        mesh_path=session.mesh_path,
        K=K, rgb=rgb, depth_mm=depth_mm,
        mask=session.cutie_last_mask   # ← Cutie 提供的 mask
      )
      session.last_fp_pose = new_pose
      return True
    except Exception:
      return False
```

### 防堆积逻辑

```python
# 核心原则: 前一帧 FP 没回来, 不发新的
# 每个 session 维护 fp_pending flag

if not session.fp_pending:
    session.fp_pending = True
    发请求
else:
    跳过这帧  # 不堆积, 等上一帧回来
```

### 多个物体的 ZMQ socket 管理

FoundationPoseClient 内部用了 `zmq.REQ` — REQ 是 strict send/recv 交替的，不能同时发两帧。所以需要**每个物体一个独立的 fp_client**:

```python
# 初始化时每个 session 创建独立 fp_client
for each object:
    fp_client = FoundationPoseClient(address, timeout_ms=15000)
```

---

## 六、Cutie 引擎封装 (cutie_engine.py)

```python
class CutieEngine:
    """Cutie 模型封装: 单物体独立 InferenceCore。"""
    
    def __init__(self, model_path=None):
        self._model = get_default_model()
        self._processor = InferenceCore(self._model, cfg=self._model.cfg)
        self._processor.max_internal_size = -1  # 不缩放
    
    def initialize(self, image_bgr, mask):
        """首帧初始化。"""
        image_rgb = cv2.cvtColor(image_bgr, cv2.COLOR_BGR2RGB)
        image_tensor = torch.from_numpy(image_rgb).permute(2,0,1).float() / 255.0
        
        mask_tensor = torch.from_numpy(mask.astype(np.int64))
        
        prob = self._processor.step(image_tensor, mask_tensor,
                                     objects=[1], idx_mask=False)
        mask_out = self._processor.output_prob_to_mask(prob, segment_threshold=0.1)
        return mask_out.cpu().numpy().astype(np.uint8)
    
    def track(self, image_bgr):
        """跟踪: 从memory bank传播mask到当前帧。"""
        image_rgb = cv2.cvtColor(image_bgr, cv2.COLOR_BGR2RGB)
        image_tensor = torch.from_numpy(image_rgb).permute(2,0,1).float() / 255.0
        
        prob = self._processor.step(image_tensor)
        mask = self._processor.output_prob_to_mask(prob, segment_threshold=0.1)
        return mask.cpu().numpy().astype(np.uint8)
    
    def reset(self):
        """清空memory bank, 用于 re-initialize。"""
        self._processor.clear_memory()
```

### Cutie 模型共享

多个 CutieEngine 实例**共享同一个 CUTIE model weights**，但每个有独立的 InferenceCore (独立的 memory bank):
- Model weights: ~300MB (只加载一次)
- Per-instance memory: ~200MB/物体 (独立)

---

## 七、mask → 3D 位置反投影

```python
def mask_to_camera_point(mask, depth_mm, K):
    """
    mask: [H,W] uint8 0/1
    depth_mm: [H,W] uint16
    K: 3×3 camera intrinsics
    → 返回相机系 3D 位置 [x,y,z] 单位 m
    """
    # 取 mask 内深度中值
    ys, xs = np.where(mask > 0)
    if len(xs) == 0:
        return None
    cx_mask = np.median(xs)
    cy_mask = np.median(ys)
    
    # 中心区域 patch (20×20) 取深度中值
    patch = depth_mm[max(0,int(cy)-10):int(cy)+10,
                      max(0,int(cx)-10):int(cx)+10]
    valid = patch[patch > 0]
    if len(valid) < 5:
        return None
    z_mm = np.median(valid)
    z_m = z_mm / 1000.0
    
    # 反投影
    x = (cx_mask - K[0,2]) * z_m / K[0,0]
    y = (cy_mask - K[1,2]) * z_m / K[1,1]
    
    return np.array([x, y, z_m], dtype=np.float64)
```

---

## 八、与下游模块的接口

```
foundationpose_coordinator
  │  /object_pose/target      (相机系, FP 6D, ≤5Hz)
  │  /object_pose/cutie_pos   (相机系, Cutie 3D, 30Hz)
  │
  ├─ 替换原来 object_pose_pkg 的角色
  │  (object_pose_pkg 从 /tracking/result 读 bbox 自己做深度投影)
  │
  └─ Kalman 新增订阅 /cutie_pos，相机系滤波
```

**坐标系说明**:
- coordinator 所有输出都在**相机系** (`header.frame_id = camera_frame`)
- Kalman 在相机系滤波
- Kalman 输出时 TF → base_link
- Planner 拿到的照旧是 base_link 下的 ObjectPoseArray

---

## 九、参数

```yaml
/foundation_pose_coordinator_node:
  ros__parameters:
    # 远程服务
    samhq_url: "http://192.168.10.242:9003"
    fp_address: "tcp://192.168.10.242:5555"
    hunyuan3d_url: "http://192.168.10.242:18081"
    hunyuan3d_timeout: 180        # ~2min mesh 生成
    
    # Cutie
    cutie_model_path: ""         # 空=自动下载
    cutie_seg_threshold: 0.1
    
    # 跟踪
    fp_interval: 0.2             # FP 调用间隔 (s) = 5Hz
    fp_timeout_ms: 15000         # register 超时
    
    # 深度
    depth_min_valid_pixels: 5    # mask 内最少有效深度像素
    
    # 坐标系
    camera_frame: "camera_color_optical_frame"
    
    # 话题
    target_topic: "/object_pose/target"
    cutie_pose_topic: "/object_pose/cutie_pos"
```

---

## 十、启动流程

```bash
# 1. 远程服务已运行 (待确认: FP + SAM-HQ)
# 2. Cutie 模型权重已就位
# 3. 启动 coordinator

ros2 launch foundationpose_pkg foundation_pose_coordinator.launch.py

# 4. VLM 启动后, 发指令时调用 /foundation_pose/init
#    (替代原来调 /tracking/start)
```

---

## 十一、与旧模块的关系

| 旧模块 | 处理 | 说明 |
|--------|------|------|
| `object_pose_pkg` | **退役** | 被 coordinator 替代 (直接发 3D position, 不需要深度投影那一步) |
| `tracking_pkg` (OSTrack) | **退役** | 被 coordinator 内置的 Cutie 替代 |
| `kalman_predictor` | **保留 + 改造** | 新增 `/cutie_pos` 订阅 + `update_xyz` |
| `global_planner` | **不改** | 读 `/object_pose/predicted` 接口不变 |
| `vlm_engine_pkg` | **小改** | `/tracking/start` 换成 `/foundation_pose/init` |
