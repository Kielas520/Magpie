# Global Planner 双轴架构重构

> 日期：2026-07-10
> 状态：设计中

---

## 一、问题分析

### 1.1 当前代码的两个对齐概念混用

抓取任务中存在两个独立的对齐概念：

| 概念 | 含义 | 当前实现 | 问题 |
|------|------|---------|------|
| 下探方向（approach） | TCP 从哪个方向逼近物体 | `compute_approach_axis_v3` 从物体 6D 朝向 + TCP 位置联合选轴 | FoundationPose 帧间翻转导致方向突变；与夹爪对齐共用同一根物体轴作为输入 |
| 夹爪朝向（grasp） | 夹爪沿物体的哪个截面张开 | `check_grasp_feasibility` 在 approach 法平面投影 bbox，取最短边 | 逻辑本身正确，但 approach 不稳导致级联问题 |

### 1.2 关键缺陷

- **`compute_approach_axis_v3`** 同时考虑 TCP 视线 + 物体朝向 + 垂直偏好，FoundationPose 朝向抖一下 axis 可能翻，导致 approach 突变
- **跟踪阶段没有提前旋转 EE 朝向**，到了 GRIPPING 才转，中间有一段姿态突变

---

## 二、新设计

### 2.1 核心原则

1. **下探轴和夹爪朝向轴严格分离**：各用各的参数定义，EE 三根轴中两根分配给这两个功能，第三根正交补全
2. **下探方向由物体几何决定，不受 FP 姿态抖动影响**：选轴只看物体哪根轴最接近垂直，不参考 TCP 位置；符号由 TCP→物体向量投影决定，TCP 不动方向就不翻
3. **跟踪阶段就旋转到位**：`_build_track_pose` 输出完整 6DoF，EE 在跟踪时就已经是正确姿态

### 2.2 两个轴参数

```yaml
gripper_axis: 0              # [已有] 夹爪朝向轴对应 EE 哪根轴: 0=X, 1=Y, 2=Z
approach_axis_idx: 2         # [新增] 下探轴对应 EE 哪根轴:   0=X, 1=Y, 2=Z
                              #        必须 ≠ gripper_axis
```

例: `gripper_axis=0, approach_axis_idx=2` 表示 EE_X 做夹爪朝向，EE_Z 做下探方向，EE_Y 正交补全。

### 2.3 下探方向计算 `compute_approach_dir`

```
输入: orientation(Quat), obj_pos(3), tcp_pos(3), max_tilt_deg=45.0

1. quaternion_to_axes(orientation) → 物体世界系三轴 X_obj, Y_obj, Z_obj
2. 遍历 ±X_obj, ±Y_obj, ±Z_obj 共 6 个方向，
   找与地面法线 [0,0,-1] 夹角最小的 → selected_dir（有符号方向）
3. 所选方向与 [0,0,-1] 夹角 > max_tilt_deg → fallback [0,0,-1]
4. tcp_to_obj = normalize(obj_pos - tcp_pos)
5. approach_dir_proj = dot(tcp_to_obj, selected_dir) * selected_dir
   → 沿 selected_axis_line 上指向物体的分量
6. normalize(approach_dir_proj) 就是 approach_dir

返回: approach_dir(3), selected_axis_idx(0/1/2)

符号稳定性: TCP 在物体上方 → dot(tcp_to_obj, 垂轴) > 0 → 方向朝下。
           TCP 不动时方向不变，与 FP 四元数抖动无关。
```

**与旧版的区别**:

| | 旧 `compute_approach_axis_v3` | 新 `compute_approach_dir` |
|---|---|---|
| 候选来源 | TCP 视线 + 物体轴向 + 垂直偏好 → 总得分 | 只选最接近垂直的物体轴 |
| 方向符号 | 由候选轴符号决定 | 由 TCP→物体向量投影决定 |
| FP 抖动影响 | 有（物体轴翻转 → 候选轴变更） | 无（除非三轴整体翻 >max_tilt_deg） |

### 2.4 夹爪对齐 `check_grasp_feasibility`

**逻辑不变**。将 bbox 三轴投影到 approach_dir 的正交平面上，取最短投影边：

```
cos_angle = abs(dot(obj_axis, approach_dir))
proj = dims[i] * sqrt(1 - cos_angle²)
→ 最短 proj 对应的 obj_axis 在法平面上的投影方向 = grasp_line_dir
```

- `approach_dir` 对应的那根物体轴投影为 0，必然被跳过
- grasp_line 是无符号直线方向（±均可，yaw flip 后定）

### 2.5 EE 姿态构建 `build_grip_pose`

```python
def build_grip_pose(
    approach_dir,          # (3,) 下探轴世界系方向，指物体内部
    grasp_line_dir,        # (3,) 夹爪对齐线方向（无符号直线）
    obj_position,          # (3,) 参考位置
    approach_offset,       # float 沿 approach 的偏移
    approach_axis_idx,     # int EE哪根轴做下探轴
    gripper_axis,          # int EE哪根轴做夹爪朝向轴
    current_ee_quat=None,  # Quaternion | None 当前EE姿态，用于yaw flip
) -> (pos_3d, quat_tuple):
```

假设 `approach_axis_idx=2, gripper_axis=0`（最常见配置）：

```
Z_ee = approach_dir                              # EE Z 指向物体
X_ee = grasp_line_dir - dot(grasp_line_dir, Z_ee) * Z_ee
X_ee = normalize(X_ee)                           # 投影到Z法平面
Y_ee = cross(Z_ee, X_ee)                         # 右手系补全
X_ee = cross(Y_ee, Z_ee)                         # 再正交化

# yaw flip: grasp_line 是直线，±X_ee 都合法
# 绕 Z_ee 旋转 180°，选离 current_ee_quat 更近的那个方向
```

**辅助轴**: 第三根轴由前两根 axis + cross product 完全决定，无需额外参数。

### 2.6 TCP 悬停位置 `_build_track_pose`

```
输入: obj_pose（位置 + 朝向 + dims）

1. compute_approach_dir(orientation, obj_pos, tcp_pos) → approach_dir
2. ray_bbox_intersection(tcp_pos, obj_pos, orientation, dims) → (distance, contact_point)
   - 从 TCP 向物体中心引射线，求与 AABB 的交点
   - 无交点 → contact_point = obj_pos（fallback）
3. above_dir = normalize(tcp_pos - contact_point)     # 从交点到TCP，即"上方"
4. target_pos = contact_point + above_dir * hover_height(0.28)
5. check_grasp_feasibility(orientation, dims, approach_dir, gripper_width) → grasp_line_dir
6. build_grip_pose(approach_dir, grasp_line_dir, target_pos, 0.0, ...) → target_pose

发布: /arm_cmd (mode=track, target_pose)
      /global_planner/target_pose_marker (RViz 可视化)
```

**悬停位置在物体 bbox 表面上方 28cm**，沿 above_dir 方向（指向 TCP）。跟踪收敛后 above_dir ≈ approach_dir 的反方向。

### 2.7 跟踪阶段 `_step_moving`

```
- perp_dist: EE 到 target_pose 的法平面距离（参考 approach_dir）
- 稳定检测: 垂轴距离 < ee_is_close_dist_tol AND 物体累积位移 < 3cm AND 持续时间 > move_to_stable_timeout
- 稳定后推进到 GRIPPING
- track 指令包含完整 6DoF：EE 在跟踪期间已经旋转到了正确的抓取姿态
```

### 2.8 抓取阶段 `_step_gripping`

```
phase 0: 初始化
  - 复用跟踪阶段的 approach_dir（从 self 中读取缓存值）
  - 计算下探初始距离 d_start = |TCP → bbox交点|
  - grip_target = bbox交点 + approach_dir * grip_target_overshoot(0.5)
    → workspace 会截停

phase 1: 沿 approach_dir 下探
  - 每帧: ray_bbox_intersection(tcp, obj_center, orientation, dims) → d_surface
  - 无交点 → d_surface = |TCP - obj_center| (fallback)
  - d_surface ≤ ee_obj_grip_dist_tol[0] → 立即夹紧
  - d_surface ≤ ee_obj_grip_dist_tol[1] AND (stalled 0.5s OR workspace截停) → 夹紧
  - 记录 _actual_descent = d_start - d_trigger

phase 2: 发送夹紧指令，等待 gripper 状态反馈
  - gripper_is_closed OR gripper_grip_check_timeout → phase 3

phase 3: 沿 -approach_dir 抬升
  - lift_amount = _actual_descent + (table_lift_margin if is_on_table else 0)
  - 抬升到目标位置，稳定后 advance
```

### 2.9 释放阶段 `_step_releasing`

```
- 发送张开指令，等待确认
- 沿 -approach_dir 抬升 _actual_descent + 附加量
- 完成后 advance
```

---

## 三、RViz 可视化

### 3.1 新增参数

```yaml
debug_target_pose: false
debug_target_pose_topic: "/global_planner/target_pose_marker"
```

### 3.2 Marker 定义

每帧 `_build_track_pose` 后（或 `_step_moving` / `_step_gripping` 中）发布 `MarkerArray`：

```
namespace: "target_pose"
id: 0 → CUBE (0.03m边长), 橙色(1,0.5,0,0.8), 标记目标位置
id: 1 → ARROW (0.15m长),  红色(1,0,0),  EE_X 方向 (gripper_axis)
id: 2 → ARROW (0.15m长),  绿色(0,1,0),  EE_Y 方向 (辅助轴)
id: 3 → ARROW (0.15m长),  蓝色(0,0,1),  EE_Z 方向 (approach_axis)
lifetime: 0.5s (超过不发时自动消失)
frame_id: base_link
```

### 3.3 实现方式

在 `global_planner_node.py` 中新增 `_publish_target_pose_marker(target_pose, approach_axis_idx, gripper_axis)` 方法，使用 `visualization_msgs/MarkerArray`。在 `_build_track_pose` 和 `_step_gripping` 的 phase 1 中调用。

---

## 四、改动文件与清单

### 4.1 `axis_align.py`（437 行 → 约 300 行）

**新增**:
- `compute_approach_dir(orientation, obj_pos, tcp_pos, max_tilt_deg) -> (approach_dir, axis_idx)`

**重写**:
- `build_grip_pose(approach_dir, grasp_line_dir, obj_position, approach_offset, approach_axis_idx, gripper_axis, current_ee_quat) -> (pos, quat)`

**删除**:
- `compute_approach_axis`（66-101 行）
- `compute_approach_axis_v3`（106-180 行）
- `DEFAULT_CANDIDATES`（20-26 行）
- 旧版 `build_grip_pose`（367-437 行）

**保留不变**:
- `quaternion_to_axes`
- `ray_bbox_intersection`
- `is_on_table`
- `check_grasp_feasibility`
- `_quat_multiply`, `_quat_angular_distance`, `_quat_from_rotation_matrix`

### 4.2 `global_planner_node.py`（993 行 → 约 900 行）

**新增**:
- 参数: `approach_axis_idx`, `debug_target_pose`, `debug_target_pose_topic`
- 成员: `self._approach_axis_idx`, `self._gripper_axis`, `self._approach_dir`, `self._selected_axis_idx`, `self._grasp_line_dir`
- 方法: `_publish_target_pose_marker(target_pose)`
- 导入: `from visualization_msgs.msg import Marker, MarkerArray`

**修改**:
- `_declare_parameters`: 新增 3 个参数，删除 `orientation_change_threshold`
- `_build_track_pose`: 使用 `compute_approach_dir` + 新 `build_grip_pose`；跟踪阶段就输出完整 6DoF
- `_step_moving`: approach_dir 缓存到 self；稳定检测逻辑不变
- `_step_gripping`: 复用缓存的 approach_dir/grasp_line_dir；下探方向沿 approach_dir
- `_step_releasing`: 抬升方向沿 -approach_dir
- `_setup_pub_sub`: 新增 `_target_pose_marker_pub`

**删除**:
- `_compute_approach`（160-193 行）
- `_get_approach_axis`（239-241 行）
- `_current_approach_axis` 相关所有引用
- `_grip_approach_axis` 相关所有引用
- `_grip_descend_obj_pos` / `_grip_descend_dims`
- `_lift_direction`（替代为 -approach_dir）
- `orientation_change_threshold` 参数

### 4.3 `config/global_planner.yaml`

```yaml
# 新增
approach_axis_idx: 2              # 下探轴: 2=Z-down (从上往下抓)
debug_target_pose: false
debug_target_pose_topic: "/global_planner/target_pose_marker"

# 删除
orientation_change_threshold: 0.1  # [删除] 四元数跳变保护，新方案不需要
```

### 4.4 不改的文件

`pose_manager.py`, `task_parser.py`, `constraint.py`, `tracking_test_node.py`, `setup.py`, `setup.cfg`, `package.xml`, `launch/global_planner.launch.py`

---

## 五、参数变更汇总

| 动作 | 参数 | 值 | 说明 |
|------|------|----|------|
| 新增 | `approach_axis_idx` | `2` | EE 哪个轴做下探轴 (0/1/2) |
| 新增 | `debug_target_pose` | `false` | RViz 可视化 TCP 目标位姿 |
| 新增 | `debug_target_pose_topic` | `"/global_planner/target_pose_marker"` | Marker 发布话题 |
| 删除 | `orientation_change_threshold` | — | 新方案不需要四元数跳变保护 |

---

## 六、桌面物体特殊处理

桌面物体 (bbox 底面 + margin ≤ table_z) 的 approach_dir 直接锁 `[0,0,-1]`，不跑 `compute_approach_dir`：

```
if is_on_table(obj_pos, dims, table_z):
    approach_dir = [0, 0, -1]
else:
    approach_dir, _ = compute_approach_dir(...)
```

原因：
1. 桌面物体永远从正上方下探最安全
2. 夹爪对齐 (`check_grasp_feasibility`) 仍然用物体 6D 朝向投影到 XY 面取最短边
3. `build_grip_pose` 仍然生成完整 6DoF 姿态（approach 锁 [0,0,-1]，grasp 仍用 bbox 投影）
4. `_step_gripping` 中的 `is_on_table` 抬升 margin 判断保持一致

非桌面物体（悬挂/侧方）继续用 `compute_approach_dir` 从物体 6D 朝向选轴。

---

## 七、关键约束与边界情况

| 场景 | 处理方式 |
|------|---------|
| `gripper_axis == approach_axis_idx` | 启动时日志 error，视为配置错误 |
| 物体三轴均不在 max_tilt_deg(45°) 内 | approach_dir fallback 为 [0,0,-1] |
| 射线与 bbox 不相交 | d_surface/location 用物体中心替代 |
| TCP 在物体正下方 | tcp_to_obj 朝上，dot 投影后朝物体方向 |
| workspace 截停下探 | `is_segment_blocked` + `hit_max` → 立即夹紧 |
| 抬升目标超出 workspace 顶面 | `is_segment_blocked` + EE 稳定 → 判定到位 |
| FP 四元数帧间 180° 翻转 | 选轴只看最接近垂直轴，不受翻转影响 |
| 悬浮物体（非桌面） | 抬升不加 table_lift_margin |

---

## 七、实现顺序

| 步骤 | 文件 | 内容 |
|------|------|------|
| 1 | `axis_align.py` | 新增 `compute_approach_dir`；重写 `build_grip_pose`；删除旧函数 |
| 2 | `global_planner.yaml` | 参数增删 |
| 3 | `global_planner_node.py` | 参数声明 → `_build_track_pose` → `_step_moving` → `_step_gripping` → `_step_releasing` → 删除旧代码 |
| 4 | `global_planner_node.py` | 新增 `_publish_target_pose_marker` + Marker 发布器 |
| 5 | 所有文件 | 单元验证 + 上机测试 |
