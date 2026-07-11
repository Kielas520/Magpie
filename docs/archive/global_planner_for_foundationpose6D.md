# global_planner 适配 FoundationPose 6-DoF 设计

> **状态**: 设计完成，待实现
> **目标**: 激活 planner 中已预留的 6D 姿态基础设施，实现物体局部系偏移 + 动态抓取轴 + 姿态对齐。

---

## 一、背景

### 1.1 当前状态

planner 中 **已有完整 6D 代码但未激活** — 这些不是死代码，是当初为接入 FoundationPose 预留的：

| 方法 | 当前行为 | 原因 |
|------|---------|------|
| `best_alignment_axis()` | 返回 Z 轴 | 输入 orientation=identity |
| `_calculate_dynamic_orientation()` | 算出来 ≈ 末端朝下 | 同上 |
| `_compute_align_axis()` | 硬编码 `[0,0,-1]` | 写死的，需重写 |
| `_build_track_pose()` offset | 世界系固定偏移 | 需改为物体局部系 |
| quaternion jump protection | 从未触发 | 输入从未跳变 |

### 1.2 新数据流

```
foundationpose_coordinator
  │  /object_pose/target  (FP 6D, 相机系)
  │  /object_pose/cutie_pos (Cutie 3D, 相机系)
  │
  ▼
kalman_predictor (改造后: 相机系滤波, 15D, update_6d + update_xyz)
  │
  │  TF: camera → base_link
  │  输出真实 quaternion (不再是 identity)
  │
  ▼
global_planner (PoseManager)
  │  obj_orientation = 真实姿态 → 以下代码被激活:
  │  _compute_align_axis(R_obj) → 动态抓取轴
  │  _calculate_dynamic_orientation(R_obj) → 末端对齐物体
  │  _build_track_pose(local_offset, R_obj) → 物体局部系偏移
  │  _step_gripping() → 沿抓取轴下探
  │
  ▼
ur_rtde_control → servoL / moveL (不改)
```

### 1.3 姿态兜底

**由 Kalman 负责** — 初始化时 `orientation=(0,0,0,1)` (默认朝上)，收到 FP 数据后自然覆盖。Planner 不做退化检测。

---

## 二、核心改造点

### 2.1 Offset: 物体局部坐标系

```python
# 旧: _build_track_pose()
target.x = obj.x + approach_x_offset  # 世界系固定

# 新:
local_approach = [lx, ly, lz]           # 物体局部系, lz=悬停高度
R_obj = quaternion_to_rotation(obj.quat)
world_offset = R_obj @ local_approach   # 旋转到世界系
hover_pos = obj.position + world_offset
```

参数: `local_approach_x/y/z` 替代 `approach_x_offset`, `approach_y_offset`, `track_safe_dist_obj`。

### 2.2 动态抓取轴 (`_compute_align_axis`)

```python
def _compute_align_axis(self, R_obj: np.ndarray) -> np.ndarray:
    obj_axes = R_obj  # 3×3, 每列=物体局部轴在世界系的方向

    candidates = np.array([
        [0, 0, -1],   # 正上方
        [0, -1, 0],   # 前方
        [-1, 0, 0],   # 侧方
        [0, 1, 0],    # 后方
        [1, 0, 0],    # 另一侧
    ])

    best_score = -1.0
    best_axis = None
    for cand in candidates:
        for i in range(3):
            obj_axis = obj_axes[:, i]
            sim = max(abs(np.dot(obj_axis, cand)),
                      abs(np.dot(-obj_axis, cand)))
            if sim > best_score:
                best_score = sim
                best_axis = obj_axis * np.sign(np.dot(obj_axis, cand))
    return best_axis
```

debug 选项 (`debug_draw_approach: true`): RViz 画箭头从悬停点指向下探方向。

### 2.3 末端抓取姿态 (`_compute_grip_orientation` 新增)

```python
def _compute_grip_orientation(self, R_obj, approach_axis_world):
    Z_ee = -approach_axis_world                     # 末端 Z → 下探方向

    # 次要轴: 与下探轴正交的物体轴, 约束夹爪自旋
    secondary = self._compute_secondary_axis(R_obj, approach_axis_world)

    Y_ee = secondary
    X_ee = np.cross(Y_ee, Z_ee)
    Y_ee = np.cross(Z_ee, X_ee)  # 修正正交

    R_grip = np.column_stack([X_ee, Y_ee, Z_ee])
    return rotation_to_quaternion(R_grip)
```

### 2.4 下探改造 (`_step_gripping`)

```python
# 旧: 沿世界 Z-down
descend_dir = [0, 0, -1]
target_z = obj_z - grip_z_offset

# 新: 沿抓取轴
descend_dir = approach_axis
target = obj_position + descend_dir * grip_depth
```

参数: `grip_depth` 替代 `grip_z_offset`。

---

## 三、参数变化

### 新增

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `local_approach_x` | `0.0` | 物体局部系悬停 X (m) |
| `local_approach_y` | `0.05` | 物体局部系悬停 Y (m) |
| `local_approach_z` | `0.32` | 物体局部系悬停 Z (m) |
| `grip_depth` | `0.08` | 下探深度 (m) |
| `fallback_approach_axis` | `[0,0,-1]` | 紧急回退轴 |
| `debug_draw_approach` | `false` | RViz 可视化抓取轴 |

### 废弃

| 参数 | 替代 |
|------|------|
| `approach_x_offset`, `approach_y_offset` | `local_approach_x/y/z` |
| `track_safe_dist_obj` | `local_approach_z` |
| `grip_z_offset` | `grip_depth` |
| `ee_down_orientation_*` | 动态 `_compute_grip_orientation` |

### 保留

`ee_is_close_dist_tol`, `move_to_stable_thresh`, `move_to_stable_timeout`, `lift_margin`, `orientation_change_threshold`, `workspace_corners`, `ur5_gohome_pose`

---

## 四、改动清单

| 文件 | 改动 |
|------|------|
| `axis_align.py` | 重写: 输入 `R_obj` 3×3, 输出世界系抓取轴 |
| `global_planner_node.py` | 重写: `_compute_align_axis`, `_compute_grip_orientation`(新增), `_build_track_pose`, `_step_gripping` |
| `global_planner.yaml` | 参数更新 |

**不改**: `pose_manager.py`, `constraint.py`, `task_parser.py`, `tracking_test_node.py`, `launch/`

---

## 五、实施顺序

| 阶段 | 内容 |
|------|------|
| 1 | `axis_align.py` 重写 |
| 2 | `_compute_align_axis`, `_compute_grip_orientation` |
| 3 | `_build_track_pose` 局部系 offset |
| 4 | `_step_gripping` 下探方向 |
| 5 | debug 可视化 |
