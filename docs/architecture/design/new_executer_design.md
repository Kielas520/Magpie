# 重构项目决策层 — global_executer 完整方案

> 日期：2026-06-08
> 状态：设计定稿，待开发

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

新建 `global_executer_pkg` 替代 `action_executor_pkg`，完全放弃 ROS Action，改用 Topic。

```
                                                    ┌────────────────────────────────┐
                                                    │       global_executer_pkg       │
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
| **global_executer_pkg** | 新建包：状态机、Topic 通信、servoL 位姿流、约束圆/Z 动态/轴对齐/工作空间约束 | 全新 |
| **ur_rtde_control_pkg** | 加 Topic 订阅 `/arm_cmd`，收到 PoseStamped 按 mode 调 servoL/moveL | 中等 |
| **vlm_engine_pkg** | 去掉 ActionClient `/action_executor/execute` → Topic 发布 `/executor/task_json` + 订阅 `/executor/state` | 中等 |
| **gripper_pkg** | `activate_gripper()` 成功后加一次 `release()`，保证初始化打开夹爪 | 极小 |
| **magpie_interfaces** | 新定义：VLM 任务触发 msg、状态机反馈 msg、arm_cmd msg（PoseStamped + mode） | 中等 |
| **magpie_bringup** | launch：`action_executor` → `global_executer` | 小 |

**不需要改**：
- `kalman_predictor`、`object_pose_pkg`、`tracking_pkg`、`foundationpose_pkg`、`voice_command_pkg`

---

## 参数表

```yaml
/global_executer_node:
  ros__parameters:
    # ── 位姿话题 ──
    pose_topic: "/object_pose/predicted"
    pose_topic_fallback: "/object_pose/target"
    use_predicted_pose: true

    # ── Z 轴动态安全 ──
    z_safety_height: 0.30           # 桌面安全平面 Z（m）
    move_to_z_min_clamp: 0.30       # Z 最低硬限位（m）
    z_release_start_dist: 0.20      # XY 距目标多远开始释放 Z（m）
    z_release_end_dist: 0.05        # XY 距目标多远完全释放 Z（m）

    # ── 约束圆 ──
    grasp_circle_radius: 0.15       # 法兰到夹爪中心距离（m），触发 grip

    # ── 超时 ──
    pose_timeout_sec: 2.0
    pose_wait_timeout_sec: 3.0
    pose_wait_poll_sec: 0.1
    move_to_tracking_timeout_sec: 20.0
    move_to_timeout_sec: 20.0

    # ── 伺服 ──
    arm_cmd_rate: 50.0              # arm_cmd 发布频率（Hz）
    servol_lookahead_time: 0.08     # UR5 servoL lookahead（s）
    servol_gain: 300.0              # UR5 servoL gain（100-500）

    # ── gohome 位姿 (Cartesian: [x, y, z, qx, qy, qz, qw]) ──
    ur5_gohome_pose: [0.0, 0.0, 0.5, 0.0, 0.0, 0.0, 1.0]

    # ── 工作空间 ──
    # 底面4点 + 顶面4点，逆时针，每面第一点最靠近 base_link
    workspace_corners: [
      [0.0, 0.0, 0.0], [0.0, 0.0, 0.0], [0.0, 0.0, 0.0], [0.0, 0.0, 0.0],
      [0.0, 0.0, 0.0], [0.0, 0.0, 0.0], [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]
    ]

    # ── 夹爪 ──
    gripper_topic: "/gripper"
    gripper_status_topic: "/gripper_status"
    gripper_cmd_delay_sec: 1.0
    gripper_grip_check_timeout: 3.0
    gripper_release_check_timeout: 3.0

    # ── 话题 ──
    task_json_topic: "/executor/task_json"
    state_topic: "/executor/state"
    arm_cmd_topic: "/arm_cmd"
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

## 待实现

- [ ] `global_executer_pkg` 包骨架（package.xml、setup.py、setup.cfg、launch）
- [ ] `/arm_cmd` msg 定义（PoseStamped + mode: track/goto）
- [ ] `/executor/task_json` msg 定义
- [ ] `/executor/state` msg 定义（状态名 + 当前 act + 错误信息）
- [ ] 状态机循环 + acts 队列 + 抢占逻辑
- [ ] Z 轴动态约束（线性插值）
- [ ] 约束圆触发 grip
- [ ] 轴对齐算法
- [ ] 工作空间 8 角点凸包约束
- [ ] gohome（moveL 到位检测 + 夹爪打开）
- [ ] 夹爪状态订阅 + 完成判定闭环
- [ ] ur_rtde_control Topic 订阅改造（servoL/moveL）
- [ ] vlm_engine ActionClient → Topic + 反馈订阅
- [ ] gripper_pkg init release
- [ ] `tools/ur5_gohome_pose.py` 扩展：读取 TCP 位姿写入 `global_executer.yaml`
- [ ] magpie_bringup launch 更新
