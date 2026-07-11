# FoundationPose 集成实现计划

> 全部子任务已实现 (2026-07-10)
> 详见 [CHANGELOG](../dev_log/CHANGELOG.md) 2026-07-09 和 2026-07-10 条目

---

## 一、整体拓扑

```
VLM → /foundation_pose/init → coordinator (首帧: SAM-HQ + Hunyuan3D→mesh + FP.register + Cutie.init)
                                    │
                          ┌─────────┼──────────┐
                          ▼         ▼          ▼
                     cutie_engine  fp_client  samhq_client  hunyuan3d_client  glb_utils
                          │         │         │
                          └────┬────┘         │
                               ▼               │
                    /object_pose/cutie_pos      │
                    /object_pose/target ◄───────┘
                               │
                               ▼
                          kalman6D (15D, 相机系, 双源)
                               │
                               ▼ TF→base_link
                    /object_pose/predicted (6D)
                               │
                               ▼
                          global_planner (axis_align → 6D grasp)
                               │
                               ▼
                          ur_rtde → UR5
```

## 二、组件清单

| # | 组件 | 文件 | 说明 |
|---|------|------|------|
| 1 | **Cutie 引擎** | `cutie_engine.py` | 本地模型封装, 启动时预加载, 类级共享 |
| 2 | **InitFoundationPose.srv** | `magpie_interfaces/srv/` | 首帧服务接口 |
| 3 | **Hunyuan3D Client** | `hunyuan3d_client.py` | 远程 mesh 生成 HTTP 客户端 |
| 4 | **GLB Utils** | `glb_utils.py` | GLB→OBJ + rgba 生成 |
| 5 | **Coordinator 节点** | `foundation_pose_coordinator.py` | 首帧管线(Hunyuan3D+FP) + 跟踪循环 |
| 4 | **Axis Align** | `axis_align.py` | 多候选世界方向匹配, 输出下探轴 |
| 5 | **Kalman6D** | `kalman6D.py` + `kalman_predictor_node.py` | 12D→15D, +update_xyz, 去前馈, 相机系滤波 |
| 6 | **GlobalPlanner** | `global_planner_node.py` | 激活6D: 局部系offset, 动态抓取轴, 姿态对齐 |
| 7 | **ObjectPose.msg** | `magpie_interfaces/msg/` | 新增 `float32[3] dimensions` |
| 8 | **Server bbox** | `magpie_srv/` | register 返回 bbox |
| 9 | **VLM 改装** | `magpie_inference.py` | `/tracking/start` → `/foundation_pose/init` |

## 三、依赖图与实施顺序

```
[1] cutie_engine ───────────────┐
[2] InitFoundationPose.srv ─────┤
[3] hunyuan3d_client ──────────┤
[4] glb_utils ─────────────────┤
                                ├──▶ [5] coordinator
[已有的 fp_client + samhq_client]─┘         │
[已有的 fp_client + samhq_client]─┘         │
[8] Server bbox ───── [fp_client 适配] ──────┤
                                            │ /cutie_pos + /target
                                            ▼
                                    [5] kalman6D
                                 [7] ObjectPose+dimensions
                                            │ /predicted (6D+dims)
                                            ▼
                              [6] global_planner + grasp_feasibility
                                    ▲
                              [4] axis_align
                                            
[9] VLM改装 — 依赖 [3] 服务就绪, 最后改
```

---

## 四、各组件关键决策

### 4.1 cutie_engine.py

- 模型启动时预加载 (~300MB weights, 类变量 `_model`)
- 路径: `foundationpose_pkg/models/cutie/`
- 每个跟踪物体独立 `InferenceCore` (独立 memory bank)
- BGR 输入 → 内部转 RGB tensor
- `segment_threshold=0.1`

### 4.2 coordinator

- 服务: `/foundation_pose/init` (接收 bbox→走首帧流程)
- 发布: `/object_pose/target` (FP 6D, ≤5Hz), `/object_pose/cutie_pos` (Cutie 3D, 30Hz)
- frame_id: `camera_color_optical_frame`
- 每物体独立 `FoundationPoseClient` (REQ 不能复用)
- FP 异步, 防堆积 (前一帧未返回不发新帧)
- 丢失恢复: FP 内部 re-register 用 Cutie 当前 mask, 不惊动 VLM
- 不判断终极丢失 — 那是 Kalman + Planner 的事

### 4.3 axis_align.py

- `quaternion_to_axes()`: 保留
- `compute_approach_axis(orientation)`: 新方法, 多候选匹配
- 候选: `[[0,0,-1], [0,-1,0], [-1,0,0], [0,1,0], [1,0,0]]`
- 返回世界系单位向量

### 4.4 kalman6D

- 15D 状态: 12D 原有 + `[ox, oy, oz]` offset
- 新增 `update_xyz(pos, r_xy, r_z)`: H_xyz 3×15, `x+ox, y+oy, z+oz`
- 删除: `get_future_pose`, `predict_mode`, `manual_predict_time`, `system_delay`, `DETECTING_THRESHOLD`, `set_predict_mode`
- 新增 `get_state()`: 只返回原点位置+姿态
- 滤波在相机系, 输出时 TF→base_link
- 参数: `r_cutie_xy=0.003`, `r_cutie_z=0.03`, `q_offset=1e-6`
- 节点侧: 新增 `/object_pose/cutie_pos` 订阅

### 4.5 global_planner

- `_compute_align_axis(R_obj)`: 替代硬编码 `[0,0,-1]`
- `_compute_grip_orientation(R_obj, approach_axis)`: 新增, 结合抓取可行性
- `check_grasp_feasibility(R_obj, dims, approach_axis, gripper_width)`: 新增, 截面宽度检查
- `_build_track_pose()`: offset 改局部系 `R_obj @ local_approach`
- `_step_gripping()`: 下探沿 `approach_axis`
- TCP yaw 限位: 选离当前末端最近的方向 (正/反 180°)
- debug: `debug_draw_approach` RViz 箭头
- 参数: `local_approach_x/y/z`, `grip_depth`, `gripper_width`, `candidate_axes`
- 不改: `pose_manager.py`, `constraint.py`, `task_parser.py`

### 4.6 ObjectPose 消息扩展

- `ObjectPose.msg`: 新增 `float32[3] dimensions` — 物体包围盒 [dx,dy,dz]
- coordinator init 时读 mesh bounds → 发布时附带 dims
- Kalman 透传 dims (不做滤波, 纯缓存)
- Planner 从 predicted 消息读取 dims

### 4.7 服务端改动 (magpie_srv)

| 文件 | 改动 |
|------|------|
| `mesh_cache.py` | 缓存 entry 加 `"bbox": mesh.bounding_box.extents` |
| `session.py` | Session 存 bbox, `register()` 返回 `(pose, bbox)` |
| `handler.py` | `_register()` response 加 bbox 字段 |
| `schema.py` | `ok_response()` 加 bbox 可选参数 |

register 返回新格式: `{"status":"ok", "pose":[[...]], "bbox":[dx,dy,dz]}`

### 4.8 VLM

- `magpie_inference.py`: `_start_tracking_batch` → 调用 `/foundation_pose/init`
- 不再调 `/tracking/start` 和 `/kalman/stop`、`/object_pose/stop`

---

## 五、文件清单与状态

| 文件 | 状态 | 位置 |
|------|------|------|
| `cutie_engine.py` | ✅ 已实现 | `foundationpose_pkg/foundationpose_pkg/` |
| `InitFoundationPose.srv` | ✅ 已创建 | `magpie_interfaces/srv/` |
| `magpie_interfaces/CMakeLists.txt` | ✅ 已更新 | |
| `hunyuan3d_client.py` | **待实现** | `foundationpose_pkg/foundationpose_pkg/` |
| `glb_utils.py` | **待实现** | `foundationpose_pkg/foundationpose_pkg/` |
| `foundation_pose_coordinator.py` | ✅ 已实现 (待加 Hunyuan3D 步骤) | `foundationpose_pkg/foundationpose_pkg/` |
| `fp_client.py` | ✅ 已实现 | `foundationpose_pkg/foundationpose_pkg/` |
| `samhq_client.py` | ✅ 已实现 | `foundationpose_pkg/foundationpose_pkg/` |
| `axis_align.py` | ✅ 已重写 | `global_planner_pkg/global_planner_pkg/` |
| `kalman6D.py` | ✅ 已改造 | `kalman_predictor/kalman_predictor/` |
| `kalman_predictor_node.py` | ✅ 已改造 | `kalman_predictor/kalman_predictor/` |
| `global_planner_node.py` | ✅ 已改造 | `global_planner_pkg/global_planner_pkg/` |
| `ObjectPose.msg` | ✅ 已修改 | `magpie_interfaces/msg/` |
| Server bbox + Hunyuan3D | ✅ 已完成 | `magpie_srv/` |
| `magpie_inference.py` | ✅ 已改造 | `vlm_engine_pkg/vlm_engine_pkg/` |
| `cutie/` (源码) | ✅ 已内置 | `foundationpose_pkg/cutie/` |
| `models/cutie/` (权重) | ⚠️ 需下载 | `foundationpose_pkg/models/cutie/` |
| `.gitignore` | ✅ 已更新 | `**/models/` |

## 六、环境依赖

```bash
# 新增
pip install hydra-core omegaconf

# 已有
pyzmq, requests, torch, numpy, opencv-python, Pillow, scipy, numba
```

## 七、Cutie 权重下载

```bash
cd foundationpose_pkg/models/cutie
wget https://github.com/hkchengrex/Cutie/releases/download/v1.0/cutie-base-mega.pth
wget https://github.com/hkchengrex/Cutie/releases/download/v1.0/coco_lvis_h18_itermask.pth
```
