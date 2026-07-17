# 重构项目决策层 — global_planner 完整方案

> 日期：2026-06-08（原始设计）
> 状态：已实现。**注意**：实际实现已从原设计大幅演进，最新架构见 [CHANGELOG](../dev_log/CHANGELOG.md) 和 [global_planner_new_params.md](global_planner_new_params.md)。本文档保留作为设计过程的历史记录。
>
> 关键演进：
> - 约束圆 → 沿对齐轴分解（垂轴逼近 + 沿轴下探）
> - Z 轴漏斗 → 唯一限位 `clamp_to_workspace`
> - 四阶段 GRIPPING → 简化沿轴下探 + workspace 截停兜底
> - 14 个死参数删除，3 个新参数新增

---

## 背景

当前决策层依赖两层 Action 级联：

```
vlm_engine ──Action──▶ /action_executor/execute ──Action──▶ /execute_pose ──RTDE──▶ UR5
```

每个 Action 都是 Goal → Accept → Feedback → Result 三次握手，涉及 ROS 序列化/DDS/Executor 调度。更致命的是**同步阻塞嵌套**：`action_executor_node` 等 `/execute_pose` 返回 result 才发下一个动作，整个任务串行阻塞。

| | 当前（Action 嵌套） | 目标（Topic） |
|---|---|---|
| 通信模式 | 请求-响应（事务型） | 发布-订阅（流式，fire-and-forget） |
| moveTo 跟踪 | 每帧一次 Action goal（阻塞发） | 30-50Hz servoL 位姿流 |
| 动作衔接 | 等 Action succeed 再发下一个 | motion blend，自动过渡 |
| 延迟来源 | Action 握手 + DDS + isSteady×5 | 仅网络传输 |

详见 `docs/architecture/trouble/tracking_defect_analysis.md` "架构根源：层级 Action 嵌套" 一节。

---

## 目标架构

新建 `global_planner_pkg` 替代 `action_executor_pkg`，完全放弃 ROS Action，改用 Topic。

```
                                                    ┌────────────────────────────────┐
                                                    │       global_planner_pkg       │
   vlm_engine ────Topic──▶ /executor/task_json       │                                 │
                  (JSON)                              │  ┌──────────────────────────┐  │
                                                      │  │  状态机                     │  │
   vlm_engine ◀────Topic─── /executor/state           │  │  GOHOME → IDLE → MOVING   │  │
                  (feedback)                          │  │    → GRIPPING → RELEASING │  │
                                                      │  └──────────────────────────┘  │
                                                      │              │                 │
   kalman_predictor ◀── /object_pose/predicted ──────▶│  Topic Sub   │  Topic Pub      │
   (或 object_pose_pkg   /object_pose/target  备用 )   │              │                 │
                                                      │              ▼                 │
                                                      │  /arm_cmd (PoseStamped + mode) │
                                                      │              │                 │
                                                      │  /gripper (Bool, 已有)         │
                                                      └──────────────┼─────────────────┘
                                                                     │
                                                                     ▼
                                                    ur_rtde_control_pkg
                                                    订阅 /arm_cmd:
                                                      mode=track → servoL
                                                      mode=goto  → moveL
                                                    保留 TF/joint_states 发布
```

### 通信方式

| 方向 | 方式 | 说明 |
|------|------|------|
| VLM → executor | Topic `/executor/task_json` | fire-and-forget，VLM 发了不管，新任务抢占旧任务 |
| executor → VLM | Topic `/executor/state` | 状态机状态反馈 |
| executor → UR5 | Topic `/arm_cmd` | PoseStamped 流：mode=track 跑 servoL，mode=goto 跑 moveL |
| executor → gripper | Topic `/gripper` (Bool) | 已有接口，保留 |
| executor ◀─ gripper | Topic `/gripper_status` (String) | 订阅夹爪状态，闭环判定夹爪完成 |
| kalman → executor | Topic `/object_pose/predicted` | 已有，保留 |
| object_pose → executor | Topic `/object_pose/target` | 备用，已有，保留 |
| executor 内部 | Lock | 多线程数据同步：位姿缓存、末端位姿、状态 |

---

## 动作模型

VLM 下发 JSON：

```json
{
  "acts": [["moveTo", "red_cup"], ["grip"], ["moveTo", "blue_box"], ["release"]],
  "objs": {"red_cup": [248, 497, 383, 912], "blue_box": [...]}
}
```

| 指令 | 来源 | 含义 |
|------|------|------|
| `moveTo <name>` | VLM acts | 连续跟踪逼近目标，到约束圆范围内自动触发 grip |
| `grip` | VLM acts | 纯夹爪闭合（发 `/gripper` True） |
| `release` | VLM acts | 纯夹爪张开（发 `/gripper` False） |
| gohome | executor 自动 | acts 全部完成后自动复位（moveL → 张开夹爪）。不在 VLM JSON 里 |

### moveTo 核心逻辑

moveTo 是唯一包含位姿运动的动作，内部统一管理：

```text
远离目标 → Z ≥ 安全高度（不靠近桌面，防碰撞）
接近目标 → Z 线性释放，允许下探
抓起后移向新目标 → Z 重新被拉到安全高度以上（自动抬升）
```

**Z 轴动态约束**：维护安全平面 `z_safety_height`。距目标超过 `z_release_start_dist` 时长锁安全高度；进入释放区间后线性过渡到 `move_to_z_min_clamp`。

**抓取触发**：约束圆 + 轴对齐
- 约束圆：以法兰中心为圆心，半径 = `grasp_circle_radius`（法兰到夹爪中心距离）
- 触发条件：约束圆 ∩ 物体中心 ≠ ∅
- 对齐轴：从 ObjectPose 的三个轴中计算旋转代价最小的作为夹爪对齐方向（不限于竖直）

**工作空间约束**：executor 内配置 8 个角点定义末端可达范围，所有下发位姿前校验。

---

## 状态机

本质是 **acts 数组的迭代器**，不硬编码流程。VLM 给什么数组就走什么顺序：

```python
acts = [["moveTo", "obj1"], ["grip"], ["moveTo", "obj2"], ["release"]]
#                         ↑ act_index 递增
```

每个 `act[0]` 决定当前状态：

| act[0] | 状态 | 行为 | 完成条件 |
|--------|------|------|---------|
| `moveTo` | MOVING | servoL 跟踪 + Z 动态 + 约束圆触发 | moveTo 内部路径走完（约束圆碰触发 grip 后抬升到位） |
| `grip` | GRIPPING | 发 `/gripper` True | 夹爪状态反馈闭合完成 |
| `release` | RELEASING | 发 `/gripper` False | 夹爪状态反馈打开完成 |
| 其他 | 跳过 | — | — |

当前 act 完成后 `act_index += 1`，读下一个。数组空了 → GOHOME。

```
                         ┌───────────────── 收到新JSON（抢占，清空acts）──┐
                         │                                               │
                         ▼                                               │
    ┌──────────────────────────────────────────────────────────────────┐ │
    │                                                                  │ │
    │   GOHOME ──到位──▶ IDLE ──收到JSON──▶ acts[0] ──完成──▶ acts[1]  │ │
    │     ▲                                                    │       │ │
    │     │                                           acts空了 ┘       │ │
    │     │                                                            │ │
    │     └──── 物体丢失 ───────────────────────────────────────────────┘ │
    │                                                                  │ │
    └──────────────────────────────────────────────────────────────────┘ │
                                                                         │
                          收到新JSON ────────────────────────────────────┘
```

**启动行为**：状态机初始状态 = GOHOME → 节点一启动即移动至复位位姿并打开夹爪 → IDLE。

**抢占**：任何状态下收到新 JSON → 中断当前任务 → 清空 acts 队列 → 从新数组的 `acts[0]` 开始。

**物体丢失**：MOVING 中物体位姿超时 → 直接 GOHOME → IDLE。

---

## 全包改动清单

| 包 | 改动 | 程度 |
|---|------|------|
| **global_planner_pkg** | 新建包：状态机、Topic 通信、servoL 位姿流、约束圆/Z 动态/轴对齐/工作空间约束 | 全新 |
| **ur_rtde_control_pkg** | 加 Topic 订阅 `/arm_cmd`，收到 PoseStamped 按 mode 调 servoL/moveL | 中等 |
| **vlm_engine_pkg** | 去掉 ActionClient `/action_executor/execute` → Topic 发布 `/executor/task_json` + 订阅 `/executor/state` | 中等 |
| **gripper_pkg** | `activate_gripper()` 成功后加一次 `release()`，保证初始化打开夹爪 | 极小 |
| **magpie_interfaces** | 新定义：VLM 任务触发 msg、状态机反馈 msg、arm_cmd msg（PoseStamped + mode） | 中等 |
| **magpie_bringup** | launch：`action_executor` → `global_planner` | 小 |

**不需要改**：
- `kalman_predictor`、`object_pose_pkg`、`tracking_pkg`、`foundationpose_pkg`、`voice_command_pkg`

---

## 参数表

```yaml
/global_planner_node:
  ros__parameters:
    # ── 位姿数据源 ──
    pose_topic: "/object_pose/predicted"    # 主位姿源 (kalman)
    pose_topic_fallback: "/object_pose/target"  # 备用 (object_pose 原始)
    use_predicted_pose: true

    # ── 悬停与安全高度 ──
    z_safety_height: 0.35          # 远场 Z 安全平面 Z（m）
    move_to_z_min_clamp: 0.24      # 下探硬限位（m），末端绝不低于此值
    track_z_offset: 0.05           # moveTo 悬停时在物体上方的 Z 偏移（m）

    # ── 抓取: 下探 → 夹紧 → 抬升 ──
    grip_z_offset: 0.17            # 下探量（m），grip 时 Z = 物体Z + 此值
    grip_z_clamp: 0.14             # grip 下探最低 Z 硬限位（m），防撞桌面
    lift_z_margin: 0.10            # grip 完成后抬升量（m），加在 grip 目标 Z 上

    # ── 末端接近偏移 ──
    approach_x_offset: -0.06       # 从物体前表面向中心补偿的 X 偏移（m）
    approach_y_offset: -0.02       # Y 偏移（m）

    # ── 抓取触发 ──
    grasp_circle_radius: 0.10      # 约束圆半径（m），法兰 XY 距物体 < 此值 + 轴对齐 → 触发

    # ── 超时 ──
    pose_timeout_sec: 3.0          # 位姿过期时间（s）
    pose_wait_timeout_sec: 5.0     # 等位姿超时（s），超时判定物体丢失
    pose_wait_poll_sec: 0.1        # 等位姿轮询间隔（s）
    move_to_tracking_timeout_sec: 20.0  # moveTo 总超时（s）
    move_to_timeout_sec: 20.0      # 单次 moveTo 超时（s）
    move_to_stable_thresh: 0.02    # 物体移动超过此距离（m）重置稳定计时
    move_to_stable_timeout: 3.0    # 物体稳定此时间（s）后退出跟踪并触发抓取

    # ── 伺服 ──
    arm_cmd_rate: 50.0             # arm_cmd 发布频率（Hz）
    servol_lookahead_time: 0.08    # UR5 servoL lookahead（s）
    servol_gain: 300.0             # UR5 servoL gain

    # ── gohome 位姿 ──
    ur5_gohome_pose: [-0.0078, -0.1653, 0.4332, -0.3864, -0.9223, -0.0093, 0.0005]  # [x,y,z,qx,qy,qz,qw]

    # ── 末端朝下姿态 (UR5 四元数) ──
    ee_down_orientation_x: 0.0
    ee_down_orientation_y: -1.0
    ee_down_orientation_z: 0.0
    ee_down_orientation_w: 0.0

    # ── 工作空间 (底面4点+顶面4点, 逆时针, 展平24元素) ──
    workspace_corners: [-0.1490, -0.0428, 0.2309, -0.6197, -0.2318, 0.2483, -0.5225, -0.6463, 0.2418, -0.1369, -0.6521, 0.2446, -0.0162, -0.1903, 0.5683, -0.5497, -0.2152, 0.5659, -0.4524, -0.5772, 0.4253, -0.1112, -0.6856, 0.4832]

    # ── 夹爪 ──
    gripper_topic: "/gripper"
    gripper_status_topic: "/gripper_status"
    gripper_cmd_delay_sec: 1.0
    gripper_grip_check_timeout: 3.0     # 闭合超时（s）
    gripper_release_check_timeout: 3.0   # 打开超时（s）

    # ── Topic 名 ──
    task_json_topic: "/executor/task_json"
    state_topic: "/executor/state"
    arm_cmd_topic: "/arm_cmd"

    # ── 调试 ──
    debug_tracking: true
```

---

## core 模块

| 模块 | 职责 |
|------|------|
| `state_machine.py` | 状态机循环：GOHOME → IDLE → MOVING → GRIPPING → RELEASING，状态切换条件检查，抢占逻辑，acts 队列管理 |
| `pose_manager.py` | 从 ObjectPoseManager 演进：订阅 `/object_pose/predicted` + `/object_pose/target` 备用、Lock 保护缓存、query / wait |
| `arm_publisher.py` | 高频发布 `/arm_cmd`（PoseStamped 流，mode 标注），gohome 用 moveL |
| `constraint.py` | 工作空间 8 角点凸包校验、Z 轴动态安全高度线性插值、约束圆计算与触发判定 |
| `axis_align.py` | ObjectPose 三轴分析、旋转代价计算、最小代价轴对齐 |
| `task_parser.py` | VLM JSON 解析：acts 列表、objs 字典 |

---

## 开发进度 (已全部实现)

- [x] `global_planner_pkg` 包骨架（package.xml、setup.py、setup.cfg、launch）
- [x] `/arm_cmd` msg 定义（PoseStamped + mode: track/goto）
- [x] `/executor/task_json` msg 定义
- [x] `/executor/state` msg 定义（状态名 + 当前 act + 错误信息）
- [x] 状态机循环 + acts 队列 + 抢占逻辑
- [x] Z 轴动态约束（线性插值）
- [x] 约束圆触发 grip
- [x] 轴对齐算法
- [x] 工作空间 8 角点凸包约束
- [x] gohome（moveL 到位检测 + 夹爪打开）
- [x] 夹爪状态订阅 + 完成判定闭环
- [x] ur_rtde_control Topic 订阅改造（servoL/moveL）
- [x] vlm_engine ActionClient → Topic + 反馈订阅
- [x] gripper_pkg init release
- [x] `tools/ur5_gohome_pose.py` 扩展：读取 TCP 位姿写入 `global_planner.yaml`
- [x] magpie_bringup launch 更新

---

## 关键特性与系统优化 (最新日志演进)

基于最近的项目开发和代码演进，系统进行了以下深度的关键特性优化：

### 1. 实时跟踪稳定性检测机制 (Stability Check)
- 引入了 `move_to_stable_thresh` 与 `move_to_stable_timeout` 参数。
- 在 `MOVING` 跟踪状态下，系统持续计算物体三维坐标的瞬时抖动量。只有当物体在指定时间（默认 3.0s）内位置变动低于设定的距离阈值（默认 0.02m）时，才判定物体达到稳定状态，从而触发下探抓取。
- 这一机制有效避免了在物体剧烈运动或视觉坐标剧烈震荡时进行盲目抓取，大大提升了抓取的成功率。

### 2. 线程安全伺服系统与 Ruckig 平滑轨迹插值
- `ur_rtde_controller` 被重构为线程安全的伺服系统。
- 引入了 **Ruckig 插值器**，通过 `ruckig_max_velocity`、`ruckig_max_acceleration` 和 `ruckig_max_jerk` 参数，为 50-125Hz 高频 `servoL` 流式控制提供了极高精度的轨迹规划与速度/加速度/加加速度平滑。
- `servoL` 控制循环由原先的 ROS 定时器回调迁移至**独立的后台高频伺服线程**中独立运行，消除因其他任务回调导致的延时抖动。
- 内部引入互斥锁 `threading.Lock` 保护控制句柄和状态变量，彻底杜绝高频并发下的异常冲突。

### 3. 完整的四阶段下探抓取状态机
- 设计并实现了完整的四阶段闭环抓取状态机流程：
  - **阶段 0**：确定下探目标高度，计算并应用末端姿态和偏移。
  - **阶段 1 (Descend)**：驱动机械臂下探。利用 `grip_z_clamp` 参数进行硬保护，防止撞击桌面。
  - **阶段 2 (Clamp)**：到位后触发夹爪闭合，检测反馈状态。
  - **阶段 3 (Lift)**：利用 `lift_z_margin` 将机械臂连同物体平稳抬升，随后切换到下一个动作。

### 4. 彻底排除 URCap 外部控制程序意外终止隐患
- 在先前的设计中，`_reset_controller_for_servo` 在初始化 servo 状态时会调用 `ctrl.stopScript()`。这句指令会向 UR 控制柜发送终止所有程序运行的指令，从而导致示教器上的外部控制 URCap 程序（External Control）意外中断（即示教器“播放键”变红关闭）。
- **已移除所有冗余的 `ctrl.stopScript()` 调用**，仅使用更安全优雅的 `ctrl.servoStop(self._accel)` 清理旧的实时运动状态，实现了不停机式、流畅的任务级联。
- 优化了调试日志显示，移除了 timedelta 在格式化时引发的异常缺陷，保障了高频实时伺服控制的长效连接稳定性。
