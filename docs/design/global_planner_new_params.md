# Global Planner 参数重构方案

> 日期：2026-06-23
> 状态：已实现 (2026-06-24)

---

## 1. 核心改动

废弃所有死掉的 Z 限位参数，抓取控制的基准从**世界坐标系 Z 轴**改为**物体对齐轴**。

### 新概念：对齐轴（Alignment Axis）

- MOVING 的跟踪位置、GRIPPING 的下探方向、RELEASING 的抬升方向，**全部以对齐轴为基准**
- 当前选定轴的方式保留不变：轴选算法 + 硬编码 `ee_down_orientation_*`（即 Z-down），后续可换

---

## 2. MOVING 阶段（水平逼近）

```
        ◆ EE_target（沿 axis 方向 track_safe_dist_obj 处）
          │
          │  perp_dist = ‖EE - obj_pos‖ 在法平面上的长度
          │  （v = EE_pos - obj_pos
          │    v_para = dot(v, axis) × axis    — 沿轴分量
          │    v_perp = v - v_para              — 垂轴分量
          │    perp_dist = ‖v_perp‖）             — 勾股
          │
          │  perp_dist ≤ ee_is_close_dist_tol → 判定到位 → advance
          │
        ──o── 物体（axis 穿心）
```

| 参数 | 类型 | 默认值 | 含义 |
|------|------|--------|------|
| `track_safe_dist_obj` | float | 0.28 | 跟踪时沿对齐轴方向离物体中心的距离 (m) |
| `ee_is_close_dist_tol` | float | 0.06 | 法平面内垂轴误差阈值，≤ 此值判定到位 (m) |

- *取代* `track_z_offset`、`grasp_circle_radius`、`track_circle_radius`

### 逻辑

每个 cycle 将 EE 到物体中心的向量分解：
1. 计算垂轴分量长度 `perp_dist`
2. 若 `perp_dist ≤ ee_is_close_dist_tol` → 水平到位 → 稳定检测 → advance 进入 GRIPPING

---

## 3. GRIPPING 阶段（沿轴下探）

```
        ◆ EE_start（记录下探起点）
          │
          │  d_para = EE 到物体中心在 axis 上的投影距离（1D）
          │
          │  策略：
          │  - 持续下探，直到 d_para ≤ min（最优抓取点）
          │  - 或被 workspace 挡住，d_para 停在 (min, max] 内 → 也触发
          │  - 记录 actual_descent = d_start - d_trigger
          │
        ──o── 物体
```

| 参数 | 类型 | 默认值 | 含义 |
|------|------|--------|------|
| `ee_obj_grip_dist_tol` | [float, float] | [0.23, 0.29] | 沿轴 1D 距离范围 [min, max] (m) |

- *取代* `grip_z_offset`、`grip_z_clamp`、`z_release_start_dist`、`z_release_end_dist`

### 逻辑

Phase 0：计算目标姿态（物体上方 `grip_tol[0]` 处，`-axis` 方向），记录起始沿轴距离 `d_start`

Phase 1：
```
if d_para ≤ min:              → 达到最优点，立即触发
elif d_para ≤ max and EE 稳定（被 workspace 挡住不再下探）:
                              → 容忍范围内，触发
else:                         → 继续下探
```
- 触发时记录 `actual_descent = d_start - d_para`

Phase 2：夹紧 + 抬升
- 抬升量 = `actual_descent` + `lift_z_margin`
- `actual_descent` 回退沿 `-axis`（下探反方向），`lift_z_margin` 沿抬升方向
- **注意**：下探目标 `_grip_target` 放在物体上方 `grip_tol[0]` 处（`-axis` 方向），与 d_para 触发点一致，避免过冲

---

## 4. RELEASING 阶段

- 张开夹爪
- 抬升量 = GRIPPING 时记录的 `actual_descent`（不再是固定参数）

---

## 5. 参数变更清单

### 新增

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `track_safe_dist_obj` | 0.28 | MOVING 沿轴悬停距离 (m) |
| `ee_is_close_dist_tol` | 0.06 | 法平面逼近阈值 (m) |
| `ee_obj_grip_dist_tol` | [0.23, 0.29] | 沿轴抓取距离范围 [min, max] (m) |

### 保留不变

| 参数 | 说明 |
|------|------|
| `pose_topic` | 主位姿源 |
| `pose_topic_fallback` | 备用位姿源 |
| `use_predicted_pose` | 是否用预测位姿 |
| `approach_x_offset` | X 补偿偏移 |
| `approach_y_offset` | Y 补偿偏移 |
| `use_dynamic_orientation` | 动态姿态开关 |
| `orientation_change_threshold` | 四元数跳变阈值 |
| `pose_timeout_sec` | 位姿过期时间 |
| `pose_wait_timeout_sec` | 等待位姿超时 |
| `move_to_timeout_sec` | 单次 moveTo 超时 |
| `move_to_stable_thresh` | 稳定检测抖动阈值 |
| `move_to_stable_timeout` | 稳定检测等待时间 |
| `arm_cmd_rate` | arm_cmd 发布频率 |
| `ur5_gohome_pose` | gohome 位姿 |
| `ee_down_orientation_*` | 临时保留（下个迭代兼容轴选择） |
| `workspace_corners` | 工作空间 8 顶点 |
| `gripper_topic` | 夹爪命令话题 |
| `gripper_status_topic` | 夹爪状态话题 |
| `gripper_grip_check_timeout` | 闭合超时 |
| `gripper_release_check_timeout` | 打开超时 |
| `task_json_topic` | VLM 任务话题 |
| `state_topic` | 状态反馈话题 |
| `arm_cmd_topic` | 机械臂指令话题 |
| `debug_tracking` | 跟踪调试日志 |
| `debug_timing` | 时序调试日志 |
| `lift_z_margin` | 抓取后抬升量（暂保留，后续可合并） |

### 删除

| 参数 | 原因 |
|------|------|
| `track_z_offset` | 被 `track_safe_dist_obj` 替代 |
| `grasp_circle_radius` | 被 `ee_is_close_dist_tol` + `ee_obj_grip_dist_tol` 替代 |
| `track_circle_radius` | 被 `ee_is_close_dist_tol` 替代 |
| `grip_z_offset` | 废弃 |
| `grip_z_clamp` | 被 workspace 覆盖 |
| `move_to_z_min_clamp` | 被 workspace 覆盖 |
| `z_release_start_dist` | 失效 |
| `z_release_end_dist` | 失效 |
| `pose_wait_poll_sec` | 死参数，函数 `wait_for_pose` 从未被调用 |
| `move_to_tracking_timeout_sec` | 死参数，只用 `move_to_timeout_sec` |
| `gripper_cmd_delay_sec` | 零引用 |
| `servol_lookahead_time` | 属于 ur_rtde_control，删除不挪动 |
| `servol_gain` | 同上 |

---

## 6. 关键设计要点

1. **唯一限位是 `clamp_to_workspace`**：所有 goto/track 指令必经此函数，其他 Z 限位参数全部冗余
2. **沿轴分解代替约束圆**：不再用 2D XY 圆或 3D 球判定，改为向量分解：垂轴 = 判定逼近，沿轴 = 判定下探深度
3. **下探目标在物体上方、抬升回退沿下探反方向**：`_grip_target` 沿 `-axis` 方向放在物体上方 `grip_tol[0]` 处，与 d_para 触发点一致，避免过冲；抬升时 `_actual_descent` 回退沿 `-axis`（纯 Z 向上），`lift_z_margin` 额外抬升沿抬升方向
4. **轴选择暂时锁 Z-down**：当前 `best_alignment_axis` 和 `ee_down_orientation_*` 不变，后续改 TCP 朝向时 MOVING/GRIPPING/RELEASING 框架无需改动

---

## 7. 待办（后续低优）

- [ ] `best_alignment_axis` 改成以 TCP 当前朝向为参考，不再是 world Z-down
- [ ] `_calculate_dynamic_orientation` 配合 TCP 朝向重构
- [ ] 废弃 `ee_down_orientation_*` 参数
