# Global Planner 缺陷分析与优化方向 (v2)

> 日期：2026-06-23，更新 2026-06-26
> 状态：持续跟踪

---

## 1. 历史遗留缺陷（v1 -> v2 期间的修复）

### 缺陷一：z_clamp 漏斗距离计算降维（已修复）

`constraint.py` 早期版本中 `z_clamp` 的 xy_dist 使用了**刚构建的目标点**而非**末端实际位姿**，导致 xy_dist ≈ `sqrt(approach_x_offset² + approach_y_offset²)` ≈ 常数，漏斗全程缩水失效。

**当前状态**：已修 — `constraint.py:110` 使用 `ee_pose.pose.position` 计算距离。

### 缺陷二：工作空间凸包约束虚设（已修复）

`check_workspace` 原先只有 `# TODO`，且主循环未调用。

**当前状态**：已修 — `ConvexHull` 凸包判定 (`constraint.py:32-43`) + `clamp_to_workspace` 射线求交钳制 (`constraint.py:45-101`) + MOVING 中 3s 越界中断 (`global_planner_node.py:418-435`)。

### 缺陷三：姿态解算被硬编码架空（已修复）

`best_alignment_axis` 计算结果被弃用，末端姿态始终用 `ee_down_orientation_*` 覆盖。

**当前状态**：已修 — `use_dynamic_orientation` 开关分支 (`global_planner_node.py:597-606`)，启用时调 `_calculate_dynamic_orientation` 并带四元数跳变保护。

---

## 2. 当前关键问题

### 问题一：GRIPPING phase 1 触发判定错误（3D 球 vs 2D 圆）

**表现**：
- 高物体（Z≈0.95）：EE 下探途中经过物体高度，dz≈0，3D 距离退化到 XY → **高空假触发抓取**
- 矮物体（Z≈0.05，桌面）：EE 被 workspace 卡在 ~0.24，dz≈0.19 → **3D 球永远无法命中**（半径 0.13 < 0.19）

**根因**：`_step_gripping::phase1`（`global_planner_node.py:707-716`）将原设计的 **2D XY 约束圆** 改成了 **3D 欧氏球距离**：

```python
dz = ee.pose.position.z - obj_pose.pose.position.z
dist_3d = math.sqrt(dx*dx + dy*dy + dz*dz)
if dist_3d <= self.p('grasp_circle_radius'):  # 3D 球，有问题
```

**影响**：高低物体都会出问题，这个逻辑对任何 Z≠clamp 的物体都不可靠。

### 问题二：grip_z_clamp 被 workspace 覆盖，形同虚设

**链路**：
```
_step_gripping phase 1:
  self._final_grip_z = self.p('grip_z_clamp')       # → 0.20
  self._grip_target.pose.position.z = 0.20
  self._publish_arm_cmd_goto(self._grip_target)
    → clamp_to_workspace(target, ee)                 # → 抬到 ~0.24
```

所有 `goto`/`track` 指令必经 `clamp_to_workspace`，目标是 0.20 还是 0.00 没有区别 — workspace 凸包底面约 0.24，**下层限位完全由 geometry 决定**。

### 问题三：perp_dist 参考点错误 — approach 偏移导致 stable 永不触发（已修复）

**表现**：EE 精确跟踪到 target 位置（误差 ~1mm），但 `stable` 始终为 0.0s，永远无法从 MOVING 推进到 GRIPPING。

**日志特征**：
```
[track] #1610 obj=(-0.268,-0.531,0.085) perp=0.070  target=(-0.318,-0.481,0.365)  ee=(-0.317,-0.482,0.365) stable=0.0s
```

**根因**：`_step_moving` 中 `perp_dist` 计算的是 **EE 到物体中心轴** 的距离（`global_planner_node.py:401-403`），但 target 本身叠加了 `approach_x_offset=-0.05` + `approach_y_offset=0.05`，导致 target 偏移物体中心 `√(0.05²+0.05²)≈0.071m`。EE 完美跟踪到 target 后，perp_dist ≈ 0.07 > `ee_is_close_dist_tol(0.06)`，`close_enough` 永远为 False，稳定计时器每帧被重置。

**修复**：将 `perp_dist` 的参考点从 `obj_pt`（物体中心）改为 `target`（含 approach 偏移的目标位姿），使垂轴距离判定与发布的 track 目标一致。修改后 perp_dist ≈ 0.001 ≪ 0.06，稳定 3 秒后正常推进。

### 问题四：move_to_z_min_clamp 被 track_z_offset 垫死

**链路**：
```
MOVING 时 target.z = obj_z + track_z_offset(0.28)
  → z_clamp(ee, obj) 返回 move_to_z_min_clamp(0.25)
  → target.z (0.33+) > 0.25 → 不被钳制
  → clamp_to_workspace → target 在 workspace 内 → 不变
```

`track_z_offset(0.28)` 把 target Z 撑死在 0.28+ 的区间，**`move_to_z_min_clamp(0.25)` 永远踩不到**。

---

## 3. 参数全面审计（YAML → 实际引用）

### ❌ 完全废弃/死参数

| 参数 | 当前值 | 死因 |
|------|--------|------|
| `grip_z_offset` | 0.18 | 代码注释已标废弃 |
| `grip_z_clamp` | 0.20 | 被 `clamp_to_workspace` 覆盖 |
| `move_to_z_min_clamp` | 0.25 | 被 `track_z_offset(0.28)` 垫高，永踩不到 |
| `z_release_start_dist` | 0.20 | YAML 自己写"已弃用" |
| `z_release_end_dist` | 0.05 | 同上 |
| `pose_wait_poll_sec` | 0.1 | 只给 `wait_for_pose` 用，但 `wait_for_pose` 从未被调用 |
| `move_to_tracking_timeout_sec` | 20.0 | 代码只用 `move_to_timeout_sec` |
| `gripper_cmd_delay_sec` | 1.0 | 声明了但零引用 |
| `servol_lookahead_time` | 0.08 | 属于 ur_rtde_control_pkg |
| `servol_gain` | 300.0 | 同上 |

### 🟡 有效但功能重复/可简化的参数

| 参数 | 当前值 | 说明 |
|------|--------|------|
| `z_safety_height` | 0.40 | GRIPPING/RELEASING 抬升目标用，但最终出口仍是 `clamp_to_workspace` |
| `track_z_offset` | 0.28 | MOVING 时 target Z = obj_z + 此值，定义了跟随时的高度 |
| `grasp_circle_radius` | 0.13 | 约束圆半径，但被 phase 1 的 3D 球判定架空 |
| `lift_z_margin` | 0.20 | 抓取后抬升量，唯一明确有用 |

### ✅ 核心活跃参数

`pose_topic` / `pose_topic_fallback` / `use_predicted_pose` / `approach_x_offset` / `approach_y_offset` / `use_dynamic_orientation` / `orientation_change_threshold` / `track_circle_radius` / `pose_timeout_sec` / `pose_wait_timeout_sec` / `move_to_timeout_sec` / `move_to_stable_thresh` / `move_to_stable_timeout` / `arm_cmd_rate` / `ur5_gohome_pose` / `ee_down_orientation_*` / `workspace_corners` / `gripper_topic` / `gripper_status_topic` / `gripper_grip_check_timeout` / `gripper_release_check_timeout` / `task_json_topic` / `state_topic` / `arm_cmd_topic` / `debug_tracking` / `debug_timing`

---

## 4. 关键发现：唯一的真实限位

当前代码中所有末端位置指令的真实出口：

```
_publish_arm_cmd(mode, target)
_publish_arm_cmd_goto(target)
    ↓  (必经之路)
clamp_to_workspace(target, current_ee)
    ↓
ConvexHull 射线求交 → 钳制到凸包表面
    ↓
publish ArmCmd
```

**`clamp_to_workspace`（ConvexHull 射线求交钳制）是末端位置约束的唯一仲裁者。** 所有 Z 限位参数要么被它覆盖，要么根本碰不到。

唯一例外：GOHOME（直发 `_publish_gohome`，不走 clamp，但 gohome 位姿设计在 workspace 内）。

---

## 5. 当前工作方式总结

```
VLM ──Topic──→ /executor/task_json (acts[])
                  ↓
          GlobalPlannerNode
      ┌──────────────────────────┐
      │  状态机: GOHOME → IDLE   │
      │         → MOVING         │
      │         → GRIPPING       │
      │         → RELEASING      │
      │                          │
      │  唯一限位:                │
      │   clamp_to_workspace     │
      └──────────────────────────┘
                  ↓
          /arm_cmd (PoseStamped + mode)
                  ↓
      ur_rtde_control_pkg
    Cartesian → servoL
    Joint     → IK + servoJ
```

---

## 6. 修复与待办

- [x] GRIPPING 触发从 3D 球改为沿轴分解（垂轴判定逼近 + 沿轴判定下探）  
- [x] 参数清理：删除 14 个死参数，新增 3 个
- [x] `hit_max` 误触发：`stalled(2s)` 替代 `_check_ee_stable(0.5s)`
- [x] `_build_track_pose` 方向修正（`+axis` → `-axis`）
- [x] perp_dist 参考点从物体中心改为 target 位置（解决 approach offset 导致 stable 永不触发）
- [x] `_grip_target` 添加 `clamp_to_workspace` 前置约束（2026-06-25）
- [x] `ee_obj_grip_dist_tol` 调优：[0.19, 0.25] → [0.23, 0.29]（2026-06-26）
- [x] CycloneDDS 因 lo 接口导致 UR 臂断连，已从 deploy.sh 禁用（2026-06-26）  
- [ ] 低优：`best_alignment_axis` 改为以 TCP 朝向为参考

---

## 7. 2026-06-25/26 更新记录

### GRIPPING 阶段增强（c4dcda3, 4fd5ea6, aad6c5e）

- **grip_target workspace 约束前置**：phase 0 构建 `_grip_target` 后立即调用 `clamp_to_workspace`，确保沿轴下探目标已被截停在凸包表面，后续 `d_para` 计算基于修正后的目标
- **沿轴最优抓取深度**：`_grip_target.z = obj.z - axis[2] * grip_tol[0]`，沿对齐轴反方向（物体上方）指向最优抓取深度，与 d_para 触发点一致。**2026-06-26 修复**：原 `+ axis[2]` 将目标放物体下方，差 0.46m 导致 EE 过冲
- **phase 1 流程重组**：`arm_cmd` 持续发布移到条件检查之后，避免在 phase 转换帧冗余下发
- **参数调优**：`ee_obj_grip_dist_tol` [0.19, 0.25] → [0.23, 0.29]，适应法兰到夹爪的实际物理距离

### UR5 网络：CycloneDDS 禁用

- CycloneDDS 绑定 `lo` 接口导致 UR 臂 Ethernet 通信断开 → 从 `deploy.sh` 移除所有 CycloneDDS 相关环境变量和 `~/.bashrc` 注入
- 系统回退到默认 Fast-DDS 中间件
