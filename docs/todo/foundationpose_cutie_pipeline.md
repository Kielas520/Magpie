# FoundationPose + Cutie 管线: 全链路架构设计

> 基于 FP++ 源码分析 + Magpie 现有架构讨论的结果。
> 核心策略: VLM 唤醒 foundationpose_pkg 做首帧初始化，Cutie 做主 3D 观测，FP 做 6D 姿态修正，Kalman 异步融合。

---

## 一、整体数据流

```
                        ┌─────────────────────────┐
                        │        VLM Engine         │  (不改)
                        │   magpie_inference.py      │
                        │                            │
                        │  /vlm/task_command (srv)   │
                        │  → objs: {name: bbox}      │
                        │  → acts: [...            ] │
                        └──────┬──────────┬──────────┘
                               │          │
                /foundation_pose/init      /executor/task_json
                     (新服务)               (已有topic, 不改)
                               │          │
                               ▼          ▼
                        ┌──────────┐  ┌──────────────┐
                        │foundation│  │global_planner │  (不改)
                        │pose_pkg  │  │               │
                        │          │  │ 读 ObjectPose │
                        │协调首帧   │  │ 发 arm_cmd    │
                        └────┬─────┘  └──────▲────────┘
                             │               │
              ┌──────────────┼───────────┐   │
              ▼              ▼           ▼   │
        ┌──────────┐  ┌──────────┐  ┌──────────┐
        │ SAM-HQ   │  │ FP (ZMQ) │  │  Cutie   │
        │ (远程)    │  │ (远程)    │  │ (本地)   │
        │ bbox→mask│  │ register │  │ 2D mask  │
        └────┬─────┘  │ track_one│  │ 跟踪     │
             │         └────┬─────┘  └────┬─────┘
             │ mask         │ pose_6d     │ mask(+depth→3D)
             │              │             │
             └──────────────┴─────────────┘
                            │
                   /object_pose/target      /object_pose/cutie_pos
                   (ObjectPoseArray)        (ObjectPoseArray)
                   6D: pos + orientation    3D: pos only (quat=identity)
                            │               │
                            ▼               ▼
                        ┌──────────────────────────┐
                        │   kalman_predictor        │
                        │                            │
                        │  收到 /target → update_6d │
                        │  收到 /cutie_pos→ update_xyz│
                        │  定时器 → predict + publish│
                        └──────────────┬─────────────┘
                                       │
                              /object_pose/predicted
                              (ObjectPoseArray, 6D)
                                       │
                                       ▼
                               global_planner
```

## 二、首帧流程 (foundationpose_pkg 协调)

### 2.1 唤醒链

```
VLM 检测到物体
  │
  ├─ 旧: 调用 /tracking/start → OSTrack 开始跟踪
  │
  └─ 新: 调用 /foundation_pose/init → foundationpose_pkg 协调首帧

/foundation_pose/init 服务内部:
  │
  ├── Step 1: SAM-HQ.bbox_to_mask(rgb, bbox)
  │     耗时 ~150ms, 远程 HTTP
  │     输出: mask [H,W] uint8 0/1
  │
  ├── Step 2: FP.register(rgb, depth, K, mesh_path, mask)
  │     耗时 ~2s（首次）, 远程 ZMQ
  │     输出: pose_4×4
  │
  ├── Step 3: KF.initiate(pose_4×4)
  │     本地 CPU, <1ms
  │
  ├── Step 4: Cutie.initialize(rgb, mask)
  │     本地 GPU, ~200ms
  │     内部: 将mask写入Cutie的memory bank
  │
  └── Step 5: 返回 init_pose → VLM → 进入跟踪主循环
```

### 2.2 服务定义

```
/foundation_pose/init (新 srv):
  request:
    sensor_msgs/Image frame           # 当前帧 RGB
    sensor_msgs/Image depth           # 当前帧 depth (16UC1)
    float64[9] K                       # 相机内参 3×3 展平
    string[] object_names             # 物体名称列表
    float32[] bboxes_xyxy             # [x1,y1,x2,y2, x1,y1,x2,y2, ...]
    string[] mesh_paths               # 每个物体的mesh路径
    string frame_id                    # 相机坐标系名 (如 "camera_link")
  ---
  response:
    bool success
    float64[] init_poses              # 每个物体 4×4 pose 展平 (16 floats/物体)
    string message
```

## 三、跟踪主循环 (foundationpose_pkg 内部)

```python
# foundation_pose_coordinator.py 主循环, 每帧触发 (由相机帧驱动)

for obj in active_objects:
    # === 1. Cutie 2D 跟踪 (本地, ~30ms) ===
    mask = cutie.track(rgb)                    # [H,W] uint8 0/1
    bbox_valid = (mask.sum() > min_pixels)     # 最低有效像素阈值

    if bbox_valid:
        # mask内取深度中值 → 反投影 → TF → base_link
        depth_patch = depth[mask > 0]
        tz_cam = np.median(depth_patch) / 1000.0   # mm→m
        cx, cy = mask_to_center(mask)
        tx_cam = (cx - K[0,2]) * tz_cam / K[0,0]
        ty_cam = (cy - K[1,2]) * tz_cam / K[1,1]
        P_cam = [tx_cam, ty_cam, tz_cam]
        P_base = tf_camera_to_base @ P_cam       # TF 变换

        publish("/object_pose/cutie_pos", ObjectPoseArray(
            item=obj.name,
            position=P_base,
            orientation=(0,0,0,1)  # Cutie 不知道姿态
        ))

    # === 2. FP 6D 姿态 (远程, ~200ms) ===
    #    与 Cutie 异步运行, clock-driven而非frame-driven
    if time_since_last_fp_call > fp_interval:   # 默认 5Hz
        pose_6d = fp_client.track_one(
            session_id=obj.session_id,
            K=K, rgb=rgb, depth=depth_mm
        )
        publish("/object_pose/target", ObjectPoseArray(
            item=obj.name,
            position=pose_6d[:3,3],
            orientation=rotmat_to_quat(pose_6d[:3,:3])
        ))

    # === 3. 丢失检测 ===
    if not bbox_valid and consecutive_lost > N:
        trigger_re_register(obj)
```

### 3.1 两种输出的发布频率

```
/object_pose/cutie_pos  →  30Hz  (跟相机帧率)
/object_pose/target     →   5Hz  (FP track_one 耗时~200ms, 异步)
```

## 四、Kalman 异步融合

### 4.1 测量角色

```
Cutie 3D (30Hz):  位置主力观测
  ├── XY: mask中心, 准
  └── Z: 深度中值, 有噪声 (取决于物体形状/遮挡/相机角度)

FP 6D (5Hz):      姿态 + 位置修正
  ├── XY: mesh匹配, 中等
  ├── Z: 全局渲染优化, 较准
  └── RPY: 原始姿态, 唯一来源
```

### 4.2 Kalman 内部处理

```python
# kalman_predictor_node.py 改后的逻辑

def _on_fp_target(msg):          # /object_pose/target 回调 (5Hz)
    for obj in msg.objects:
        kf = get_or_create_tracker(obj.item)
        dt = now - kf.last_predict_time
        kf.predict(dt)
        kf.update_6d(pos=obj.pose.position, quat=obj.pose.orientation,
                     r_xyz=0.01, r_rot=0.02)   # 6D全状态测量噪声

def _on_cutie_pos(msg):          # /object_pose/cutie_pos 回调 (30Hz)
    for obj in msg.objects:
        kf = get_or_create_tracker(obj.item)
        dt = now - kf.last_predict_time
        kf.predict(dt)
        kf.update_xyz(pos=obj.pose.position,
                      r_xy=0.003, r_z=0.03)    # 仅位置, XY信赖

def _timer_cb():                 # 60Hz 发布
    for kf in trackers:
        kf.predict(dt)
        publish(kf.get_future_pose())
```

### 4.3 Kalman6D 新增 update_xyz

```python
# kalman6D.py 新增方法

def update_xyz(self, z_pos: np.ndarray,
               meas_noise_xy: float = 3e-3, meas_noise_z: float = 3e-2):
    """
    仅位置更新: 只修正 [x, y, z], 不碰姿态。
    3×12 观测矩阵 H_xyz 和 3×3 观测噪声 R_xyz。

    z_pos: [x, y, z] 世界系
    """
    self.frame_count += 1

    Z = np.array([z_pos[0], z_pos[1], z_pos[2]], dtype=np.float64)

    H_xyz = np.zeros((3, 12), dtype=np.float64)
    H_xyz[0, 0] = 1.0   # x
    H_xyz[1, 2] = 1.0   # y
    H_xyz[2, 4] = 1.0   # z

    R_xyz = np.diag([meas_noise_xy**2,
                     meas_noise_xy**2,
                     meas_noise_z**2])

    Y = Z - H_xyz @ self.X
    _fast_ekf_update_inplace_xyz(self.X, self.P, H_xyz, R_xyz, Y, self.I)
```

## 五、丢失恢复流程

```
检测到丢失:
  if not bbox_valid and consecutive_lost >= 3:
      → 状态 = RE_REGISTERING

  1. 调 FP.reset(session_id)
  2. SAM-HQ.bbox_to_mask(rgb, last_known_bbox)
  3. FP.register(rgb, depth, K, mesh, mask)  → new_pose
  4. KF.initiate(new_pose)
  5. Cutie.initialize(rgb, mask)  (或用投影bbox生成的矩形mask)
  6. 回到 TRACKING
```

## 六、文件清单

### foundationpose_pkg 新增

| 文件 | 说明 |
|------|------|
| `foundation_pose_coordinator.py` | **主节点**: 首帧协调 + 跟踪循环 + 异步发布 |
| `cutie_engine.py` | Cutie 模型封装: load/initialize/track |
| `srv/InitFoundationPose.srv` | ROS2 服务定义 (在 magpie_interfaces/srv/) |

### foundationpose_pkg 已有 (之前写的)

| 文件 | 说明 |
|------|------|
| `fp_client.py` | FP ZMQ 客户端 (register/track_one/reset) |
| `samhq_client.py` | SAM-HQ HTTP 客户端 (segment) |

### kalman_predictor 改动

| 文件 | 改动 |
|------|------|
| `kalman6D.py` | 新增 `update_xyz()` 方法, H_xyz 3×12, Mahalanobis gate |
| `kalman_predictor_node.py` | 新增 `/object_pose/cutie_pos` 订阅, 回调调 `update_xyz` |
| `kalman_predictor.yaml` | 新增 `r_cutie_xy`, `r_cutie_z` 参数 |

### vlm_engine_pkg 改动

| 文件 | 改动 |
|------|------|
| `magpie_inference.py` | `/tracking/start` 改为 `/foundation_pose/init` (约5行) |

### magpie_interfaces 新增

| 文件 | 说明 |
|------|------|
| `srv/InitFoundationPose.srv` | 首帧初始化服务 (在 magpie_interfaces/srv/) |

### 不改的

| 模块 | 原因 |
|------|------|
| global_planner | 已订阅 `/object_pose/predicted`，6D 激活即用 |
| object_pose_pkg | 被 foundationpose_pkg 替代，保留但不再使用 |
| ur_rtde_control | 已支持 6D |

---

## 七、噪声设计的注意事项 (待讨论)

当前噪声设计是把 Cutie 的 z 设大噪声、FP 的 z 设低噪声。但实际上物体做任意旋转后，"哪个轴的测量更准"不是固定的。

这个问题留到 Kalman 改造时深入讨论，可能的方案：
- 在物体局部坐标系下定义测量噪声，再旋转到世界系
- 或直接用 Mahalanobis gate 拒绝异常测量，不依赖固定噪声矩阵

---

## 八、实施顺序

| 阶段 | 内容 |
|------|------|
| 1 | `cutie_engine.py` — Cutie 模型本地加载 + initialize/track |
| 2 | `foundation_pose_coordinator.py` — 首帧协调 + 跟踪循环 |
| 3 | `InitFoundationPose.srv` + VLM 改装 |
| 4 | `kalman6D.py` 加 `update_xyz` + 节点改订阅 |
| 5 | 端到端测试 |
