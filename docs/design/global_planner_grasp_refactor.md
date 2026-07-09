# GlobalPlanner 抓取逻辑重构设计

> **目标**: 解决 FoundationPose 6D 不稳导致的轴方向翻转 + bbox 倾斜靠近桌面时的安全问题。
> **核心思想**: 用 TCP 位置定方向 + bbox 表面替物体中心。

---

## 一、问题总结

### 1.1 轴方向翻转

`compute_approach_axis()` 当前用物体轴与世界候选方向匹配，选最近的符号。FP 输出帧间不稳定时，物体 Z 轴可能 180° 翻转，导致逼近轴方向突变（从上往下突变成从下往上），机械臂往反方向走。

### 1.2 距离判断基于物体中心

当前 `per_dist`（MOVING 稳定判定）和 `d_para`（GRIPPING 触发判定）都从 TCP 到物体中心计算。大物体时物体中心距表面很远，触发余量和实际物理位置对不上。

---

## 二、逼近轴算法 (`compute_approach_axis_v3`)

### 2.1 核心思想

不匹配世界候选方向，改为由 **TCP 的位置**决定逼近方向——TCP 在物体上方不动，方向就不会翻。

### 2.2 算法

```
输入: obj_quat, obj_pos(3), tcp_pos(3), on_table(bool), max_tilt_deg

1. 将物体四元数转为 3 个世界系轴向量: X_obj, Y_obj, Z_obj

2. 构建 6 个候选方向:  ±X_obj, ±Y_obj, ±Z_obj

3. 对每个候选方向 dir:
   a. 逼近方向 approach = -dir  (从物体指向外)
   b. 如果 on_table:
        → 选 approach 与 [0,0,-1] 夹角最小的轴 (最"朝下")
   c. 否则:
        → tcp_to_obj = normalize(obj_pos - tcp_pos)
        → 垂直得分 = -approach.z  (负Z分越大越朝下)
        → 对齐得分 = dot(dir, tcp_to_obj)  (轴是否指向 TCP 视线方向)
        → 综合得分 = 对齐得分 + 0.2 * 垂直得分
   d. 约束: approach 与 [0,0,-1] 夹角 > max_tilt_deg → 淘汰

4. 从通过约束的候选中选最高分，返回其 approach

5. 全部淘汰 → fallback: approach = [0, 0, -1]
```

### 2.3 输入输出

```python
def compute_approach_axis_v3(
    orientation: Quaternion,
    obj_pos: np.ndarray,       # (3,) 物体中心 (base_link系)
    tcp_pos: np.ndarray,       # (3,) TCP 当前位置 (base_link系)
    on_table: bool = False,
    max_tilt_deg: float = 45.0,
) -> tuple[np.ndarray, int, float]:
    """
    Returns:
        approach:  (3,) 世界系单位向量，从物体指向 TCP 的方向
        axis_idx:  int, 被选中的物体轴索引 (0=X, 1=Y, 2=Z)
        sign:      float, ±1.0, 轴的正负方向
    """
```

---

## 三、抓取距离计算 (`d_surface`)

### 3.1 核心逻辑

GRIPPING 阶段下探时，每帧通过 TCP→物体中心连线与 bbox 求交，计算 TCP 到 bbox 表面的**欧氏距离**作为抓取触发依据。

```
                   ┌───────┐
                   │ bbox  │
               ┌───────────┐  ← bbox表面交点(contact_point)
               │           │
    TCP ●─────→●           │  ← d_surface = |TCP - contact_point|
               │   obj ●   │     沿射线的欧氏距离
               │           │
               └───────────┘
```

### 3.2 触发条件

```
d_surface = |TCP - contact_point|  (欧氏距离, 沿射线)

d_surface ≤ 0.165              → 立即夹紧 (hit_min)
d_surface ≤ 0.240 AND stalled  → 卡住但仍在范围内, 夹紧
d_surface ≤ 0.240 AND blocked  → workspace 截停, 夹紧
```

**关键**：`d_surface` 是射线上 TCP 到 bbox 表面交点的欧氏距离，不是沿 approach 轴的投影距离。参考范围 `[0.165, 0.24]` 对应的是夹爪物理尺寸（法兰→指尖）+ 安全余量。

### 3.3 射线与 bbox 不相交 (fallback)

当 TCP 离物体很远或角度太偏、射线完全错过 bbox 时：

```python
result = ray_bbox_intersection(tcp, obj_center, orientation, dims)
if result:
    d_surface, contact = result  # 正常路径
else:
    # fallback: 用物体中心
    d_surface = |TCP - obj_center|    # 旧逻辑
```

---

## 四、bbox 射线求交 (`ray_bbox_intersection`)

### 3.1 核心思想

从 TCP 向物体中心引射线，求与 bbox 第一个交点（表面点），用交点到 TCP 的距离替代物体中心到 TCP 的距离。

### 3.2 算法

```
输入: tcp_pos(3), obj_pos(3), obj_quat, dims[dx,dy,dz]

1. 构建射线: origin = tcp_pos, direction = normalize(obj_pos - tcp_pos)
2. 变换到物体局部坐标系: 
     R_w2o = quat_to_matrix(obj_quat).T
     origin_local = R_w2o @ (tcp_pos - obj_pos)
     dir_local = R_w2o @ direction
3. AABB = [-dx/2, dx/2] × [-dy/2, dy/2] × [-dz/2, dz/2]
4. Slab 方法求射线与 AABB 交点
5. 取 t_entry ≥ 0 (交点沿射线方向的距离)
6. contact_world = tcp_pos + direction * t_entry
7. 返回 (distance=t_entry, contact_point=contact_world)
```

### 3.3 输入输出

```python
def ray_bbox_intersection(
    tcp_pos: np.ndarray,
    obj_pos: np.ndarray,
    orientation: Quaternion,
    dims: list[float],
) -> tuple[float, np.ndarray] | None:
    """
    Returns:
        (distance, contact_point)  射线起点到 bbox 表面交点的距离和世界系交点
        None                        射线与 bbox 不相交
    """
```

---

## 四、桌面检测 (`is_on_table`)

### 4.1 算法

```
输入: obj_pos(3), dims[dx,dy,dz], table_z, margin=0.06

bbox底面 = obj.z - dims[2] / 2     # bbox 下边界
扩展底面 = bbox底面 - margin        # 加 6cm 安全余量

return 扩展底面 ≤ table_z
```

---

## 五、抓取可行性检测 (`check_grasp_feasibility`)

### 5.1 逻辑不变

已实现。将物体三轴投影到与 approach 正交的平面，取最短投影边。若最短边 ≤ gripper_width 则可行，返回 `grasp_x`（最短边在法平面上的投影方向，也即**夹爪朝向轴**应对齐的方向）。不可行 → 记录原因 → gohome。

### 5.2 关键理解

`grasp_x` 是一条**直线**（方向可正可反，差 180° 都可以夹）。选择哪一个方向的逻辑在 `build_grip_pose` 的 `select_nearest_yaw` 中。

---

## 六、抓取姿态构建 (`build_grip_pose`)

### 6.1 EE 姿态定义

约定 **EE X 轴为夹爪朝向轴**（夹爪张开方向）。

```
Z_ee = -approach     // EE Z 指向物体 (下探方向)
X_ee = grasp_x       // EE X = 最短边法平面投影 = 夹爪朝向轴
Y_ee = cross(Z_ee, X_ee) // 右手系补全
```

### 6.2 yaw 180° 翻转选择

`grasp_x` 是直线方向，`+grasp_x` 和 `-grasp_x` 都能对齐夹爪。选取离当前 EE 朝向更近的：

```python
# 姿态 A: X_ee = +grasp_x
# 姿态 B: X_ee = -grasp_x (绕 approach 转 180°)

yaw_A = 投影(grasp_quat_A, approach)
yaw_B = 投影(grasp_quat_B, approach)
yaw_cur = 投影(current_ee_quat, approach)

dA = angular_distance(yaw_cur, yaw_A)
dB = angular_distance(yaw_cur, yaw_B)

return grasp_quat_A if dA <= dB else grasp_quat_B
```

### 6.3 位置

```
grip_target = bbox表面点 + approach * (grip_depth_足够大)
```

`grip_depth` 设一个大值（如 0.5m），让 target 远超实际需要位置。真正的停止条件由 workspace 截停 + `d_surface` 距离判断共同决定。

### 6.4 输入输出

```python
def build_grip_pose(
    approach_axis: np.ndarray,     # (3,)
    grasp_x: np.ndarray,           # (3,) 夹爪朝向轴 (最短边方向)
    grip_target_pos: np.ndarray,   # (3,) 下探目标位置
    current_ee_quat: Quaternion = None,  # 当前 EE 朝向，用于 yaw 翻转
) -> tuple[np.ndarray, tuple[float]]:
    """
    Returns:
        position: (3,) 世界系位置
        quat:     (x, y, z, w) 四元数
    """
```

---

## 七、GlobalPlanner 改动

### 7.1 `_compute_approach` 重写

```python
def _compute_approach(self, orientation, obj_pose):
    tcp_pos = np.array([ee.x, ee.y, ee.z])        # 当前 TCP
    obj_pos = np.array([obj.x, obj.y, obj.z])
    dims = self._obj_dims.get(self._current_target_name)
    
    on_table = is_on_table(obj_pos, dims, self.p('table_z'))
    approach, axis_idx, sign = compute_approach_axis_v3(
        orientation, obj_pos, tcp_pos, on_table, self.p('max_approach_tilt_deg'))
    
    feasible, grasp_x, reason = check_grasp_feasibility(
        orientation, dims, approach, self.p('gripper_width'))
    
    if not feasible:
        self.get_logger().error(f'Grasp infeasible: {reason}')
        self._set_state(State.GOHOME)
        return None
    
    return approach, grasp_x, axis_idx
```

### 7.2 `_build_track_pose` 改动

```python
def _build_track_pose(self, obj_pose):
    obj_pos = np.array([obj.x, obj.y, obj.z])
    tcp_pos = 从 self._ee_pose 取
    dims = self._obj_dims.get(self._current_target_name)
    
    approach, grasp_x, axis_idx = self._compute_approach(orientation, obj_pose)
    if approach is None: return fallback
    
    # 计算 bbox 表面点
    result = ray_bbox_intersection(tcp_pos, obj_pos, orientation, dims)
    if result:
        _, contact_point = result
    else:
        contact_point = obj_pos
    
    # hover target = bbox 表面点 + approach * hover_height
    hover_target = contact_point + approach * self.p('hover_height')
    
    target.pose.position = hover_target
    
    # 姿态
    _, quat = build_grip_pose(approach, grasp_x, np.zeros(3), 0.0)
    target.pose.orientation = quat
    
    return target
```

### 7.3 `_step_moving` 改动

```python
# 旧: perp_dist = TCP 到 (通过 obj_center 的 approach 线) 的垂向距离
#     目的: 判断 TCP 是否在正确的位置 (逼近轴正上方)

# 新: 用 bbox 表面点替代物体中心
result = ray_bbox_intersection(tcp_pos, obj_pos, orientation, dims)
if result:
    dist_to_surface, contact = result
    # 将 (tcp - contact) 分解为垂向和沿轴分量
    v = tcp - contact
    v_para, v_perp = decompose_along_axis(v, approach)
    perp_dist = |v_perp|
    d_along = |v_para|
else:
    # fallback: 用物体中心
    perp_dist = 旧逻辑
```

### 7.4 `_step_gripping` 改动

```python
# phase 0: 初始化下探
obj_pos, orientation, dims = 从 pose_manager 取
approach, grasp_x, axis_idx = self._compute_approach(orientation, obj_pose)

# grip target = bbox 表面点 + approach * 大值
result = ray_bbox_intersection(tcp_pos, obj_pos, orientation, dims)
contact = result[1] if result else obj_pos   # 不相交时 fallback 到中心
grip_target_pos = contact + approach * 0.5   # 大值, workspace 会截停

grip_pos, grip_quat = build_grip_pose(
    approach, grasp_x, grip_target_pos,
    current_ee_quat=ee.pose.orientation)      # yaw 翻转选择
self._grip_approach_axis = approach

# 记录初始距离 (用于计算实际下探量)
result_0 = ray_bbox_intersection(tcp_pos, obj_pos, orientation, dims)
d_start = result_0[0] if result_0 else |tcp - obj|


# phase 1: 下探中
# 每帧用 TCP→物体中心射线与 bbox 求交, 得欧氏距离
result = ray_bbox_intersection(tcp_pos, obj_pos, orientation, dims)
if result:
    d_surface = result[0]    # |TCP - bbox表面交点| 欧氏距离
else:
    d_surface = float('inf')  # 射线未命中, 不管, 等下一帧

# ---- 注意: d_surface 是射线欧氏距离, 不是沿 approach 投影 ----
# ---- 参考范围 [0.165, 0.24] 面向的是这个欧氏距离 ----

hit_min = d_surface <= grip_tol[0]         # 0.165
hit_max = d_surface <= grip_tol[1]         # 0.240

stalled = (now - self._grip_min_d_surface_since > grip_stall_timeout)
blocked = self._constraint.is_segment_blocked(ee, self._grip_target)

if hit_min or (hit_max and (stalled or blocked)):
    → 夹紧夹爪
    → _actual_descent = d_start - d_surface  # 实际下探量


# phase 3: 抬升
if is_on_table():
    lift_amount = _actual_descent + table_lift_margin
else:
    lift_amount = _actual_descent

# 沿 -approach 方向抬升 lift_amount
# 注: 工作空间凸包底面已确保不会穿透桌面, 无需额外的 table_z 限位
```

---

## 八、参数汇总

### 8.1 `global_planner.yaml`

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `hover_height` | `0.28` | 悬停高度：从 bbox 表面沿 approach 方向的偏移 (m) |
| `ee_obj_grip_dist_tol` | `[0.165, 0.24]` | TCP 到 bbox 表面沿轴距离的抓取触发范围 [min, max] (m) |
| `gripper_width` | `0.14` | Robotiq 2F-140 最大开口 (m) |
| `grip_stall_timeout` | `0.5` | d_para 无新低后等待超时 (s) |
| `table_z` | `0.0` | 桌面在 base_link 下的 Z 高度 (m) |
| `table_lift_margin` | `0.10` | 桌面物体抓取后额外抬升量 (m) |
| `max_approach_tilt_deg` | `45.0` | 逼近轴最大偏离垂直的角度 (度) |
| `ee_is_close_dist_tol` | `0.06` | MOVING 阶段法平面内垂轴误差阈值 (m) |

### 8.2 移除的参数

`grip_depth`, `local_approach_x`, `local_approach_y`, `local_approach_z`, `lift_z_margin`, `approach_x_offset`, `approach_y_offset`, `track_safe_dist_obj`, `ee_down_orientation_x/y/z/w`

---

## 九、改动文件清单

| 文件 | 改动 |
|------|------|
| `axis_align.py` | 新增 `compute_approach_axis_v3`, `ray_bbox_intersection`, `is_on_table`；修改 `build_grip_pose` 增加 yaw 翻转 |
| `global_planner_node.py` | 重写 `_compute_approach`；修改 `_build_track_pose`, `_step_moving`, `_step_gripping`；更新参数声明 |
| `global_planner.yaml` | 参数增删 |
| `docs/design/global_planner_grasp_refactor.md` | 本文档 |

## 十一、确认事项

### 11.1 桌面安全

工作空间 3D 凸包底面已经限制了夹爪最低下探位置，无需额外的 table_z 限位。桌面保护由现有 `clamp_to_workspace` 保证。

### 11.2 d_surface 语义

- `d_surface` = `|TCP - contact_point|`，即 TCP 到 bbox 表面交点沿射线方向的**欧氏距离**
- 参考范围 `[0.165, 0.24]` 面向的是欧氏距离，不是 approach 轴投影
- 当射线与 bbox 不相交时 fallback 到 `|TCP - obj_center|`

### 11.3 桌面物体

- 逼近轴：强制选物体三轴中与垂线夹角最小的（桌面物体必须从上方抓）
- 抬升：抓完后额外加 `table_lift_margin`，确保越过物体

### 11.4 非桌面物体

- 逼近轴：TCP 视线 + 垂直偏好 + max_tilt_deg 约束
- 抬升：只抬实际下探量 `_actual_descent`

### 11.5 yaw 180° 翻转

- `grasp_x` 是直线（±方向都能对齐夹爪）
- 选 ±grasp_x 中 yaw 更接近当前 EE 朝向的方向

### 11.6 抓取不可行

- 最短投影边 > gripper_width → 直接 gohome
- bbox 尺寸来源：`ObjectPose.dimensions`（Coordinator → Kalman 透传 → Planner）

## 十二、实现顺序

1. `axis_align.py`: 新增 `compute_approach_axis_v3`, `ray_bbox_intersection`, `is_on_table`; 修改 `build_grip_pose` 增加 yaw 翻转
2. `global_planner.yaml`: 参数增删
3. `global_planner_node.py`: 参数声明 → `_compute_approach` → `_build_track_pose` → `_step_moving` → `_step_gripping`
