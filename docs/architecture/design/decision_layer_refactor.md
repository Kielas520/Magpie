# 决策层重构：放弃 Action，global_executer 替代 action_executor

> 状态：已定稿，准备开发
> 日期：2026-06-08

----

## 问题根因

当前决策层依赖两层 Action 级联：

```
vlm_engine ──Action──▶ /action_executor/execute ──Action──▶ /execute_pose ──RTDE──▶ UR5
```

每个 Action 都是完整的 Goal → Accept → Feedback → Result 三次握手，涉及 ROS 序列化/DDS/Executor 调度。更致命的是 **同步阻塞嵌套**：`action_executor_node` 等 `/execute_pose` 返回 result 才发下一个动作，整个任务串行阻塞。

详见 `docs/architecture/trouble/tracking_defect_analysis.md` "架构根源：层级 Action 嵌套" 一节。

| | 当前（Action 嵌套） | 目标（Topic） |
|---|---|---|
| 通信模式 | 请求-响应（事务型） | 发布-订阅（流式，fire-and-forget） |
| moveTo 跟踪 | 每帧一次 Action goal（阻塞发） | 30-50Hz servoL 位姿流 |
| 动作衔接 | 等 Action succeed 再发下一个 | motion blend，自动过渡 |
| 延迟来源 | Action 握手 + DDS + isSteady×5 | 仅网络传输 |

----

## 目标架构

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

### VLM → executor：Topic，fire-and-forget

VLM 发 `/executor/task_json`，不等待执行结果。executor 智能决策：新任务到 → 抢占旧任务，强制切换。

VLM 通过订阅 `/executor/state` 获取执行状态反馈。

### executor → UR5：Topic 位姿流

| mode | 用途 | UR5 接口 |
|------|------|---------|
| `track` | moveTo 跟踪物体 | servoL（高频连续伺服） |
| `goto` | gohome 复位 | moveL（单点到位） |

ur_rtde_control 订阅 Topic，收到位姿后根据 mode 调用对应 API。保留现有 TF 发布和 joint_states 发布。

### executor → gripper：已有 Topic，不动

`/gripper` Bool（True=闭合 / False=张开），模式已正确，保留不变。

----

## 动作模型

VLM JSON 协议变更：

```json
{
  "acts": [["moveTo", "red_cup"], ["grip"], ["moveTo", "blue_box"], ["release"]],
  "objs": {"red_cup": [248, 497, 383, 912], "blue_box": [...]}
}
```

| 指令 | 含义 | 注意 |
|------|------|------|
| `moveTo` | 连续逼近目标，内部管理 Z 轴约束、约束圆触发抓取 | 下探/抬升由距离自适应，不再独立为 grip 的子阶段 |
| `grip` | 纯夹爪闭合（发 `/gripper` True） | VLM acts 里的独立条目 |
| `release` | 纯夹爪张开（发 `/gripper` False） | VLM acts 里的独立条目 |
| gohome | 不在 VLM acts 里——executor 在 acts 全部完成后自动调用 | moveL 复位 → 打开夹爪 |

### moveTo 细节

moveTo 是全动作的核心，统一管理三个阶段的衔接：

```
远离目标 → Z ≥ 安全高度（不靠近桌面，防止碰撞）
接近目标 → Z 线性释放，允许下探
抓起后移向新目标 → Z 重新被拉到安全高度以上（自动抬升）
```

**Z 轴动态约束**：维护一个安全高度下限，当下一个 moveTo 目标距离远时强制执行。

**工作空间约束**：executor 内配置 8 个角点定义机械臂末端可达范围，所有位姿下发前校验。

**抓取触发条件**：
```
约束圆(可配置半径) = 以法兰中心为圆心
条件: 约束圆 ∩ 物体中心 ≠ ∅
→ 触发 grip，发 /gripper True
```

**对齐轴**：从 ObjectPose 的三轴中计算旋转代价最小的作为夹爪对齐方向。不限于竖直（取决于物体姿态数据）。

----

## 状态机

```
               ┌──────────┐
          ┌───▶│  GOHOME  │◀───────────── acts空 + 最后act完成 ──────┐
          │    └────┬─────┘                                          │
          │         │ moveL到位 + 夹爪打开                            │
          │         ▼                                                │
          │    ┌──────────┐                                          │
          │    │   IDLE   │◀────────── 收到新JSON ───────────────────┤
          │    └────┬─────┘         （抢占，重启跟踪）                  │
          │         │ 收到JSON                                        │
          │         ▼                                                │
          │    ┌──────────┐                                          │
          │    │  MOVING  │─── 约束圆碰到物体中心 ──▶ GRIPPING ───────┤
          │    │(servoL)  │─── 物体丢失 ──▶ GOHOME                    │
          │    └──────────┘                                          │
          │         │                                                │
          │         │ 收到下一个act: "grip"                           │
          │         ▼                                                │
          │    ┌──────────┐                                          │
          │    │ GRIPPING │─── 闭合完成 ──▶ MOVING（下一act或下一个moveTo）│
          │    └──────────┘                                          │
          │                                                          │
          │    收到下一个act: "release"                               │
          │         ▼                                                │
          │    ┌──────────┐                                          │
          └────│RELEASING │─── 打开完成 ──▶ MOVING                    │
               └──────────┘                                          │
                                                                     │
  acts列表空 + 最后act完成 ───────────────────────────────────────────┘
```

**启动行为**：状态机初始状态 = GOHOME。节点启动即执行 gohome（复位 + 打开夹爪），完成后自动进入 IDLE 等待任务。

**抢占**：MOVING/GRIPPING/RELEASING 状态下收到新 JSON，直接中断当前任务，清空 acts 队列，重新进入 MOVING 跟踪新目标。

----

## 全包改动清单

| 包 | 改动内容 | 程度 |
|---|---------|------|
| **global_executer_pkg** | 新建包：状态机、Topic 通信、位姿流下发、约束圆计算、轴对齐、工作空间约束 | 全新 |
| **ur_rtde_control_pkg** | 加 Topic 订阅 `PoseStamped`，收到后按 mode 调 servoL/moveL；原 ActionServer 可保留兼容或移除 | 中等 |
| **vlm_engine_pkg** | 去掉 ActionClient `/action_executor/execute` → 改 Topic 发布 `/executor/task_json` + 订阅 `/executor/state` 反馈 | 中等 |
| **gripper_pkg** | `activate_gripper()` 成功后加一次 `release()`，保证初始化打开夹爪 | 极小 |
| **magpie_interfaces** | 新定义 msg：VLM 任务触发 msg、状态机反馈 msg、arm_cmd msg（PoseStamped + mode 字段） | 中等 |
| **magpie_bringup** | launch 文件 `action_executor` → `global_executer`；更新参数/配置 | 小 |

**不需要改**：
- `kalman_predictor`、`object_pose_pkg`、`tracking_pkg`、`foundationpose_pkg`、`voice_command_pkg`

----

## global_executer 核心模块

| 模块 | 职责 |
|------|------|
| `state_machine.py` | 状态机：GOHOME/IDLE/MOVING/GRIPPING/RELEASING，状态切换条件检查 |
| `pose_manager.py` | 从现有 ObjectPoseManager 演进：订阅位姿 Topic、Lock 保护缓存、提供 query/wait |
| `arm_publisher.py` | 高频 Topic 发布 `/arm_cmd`（PoseStamped 流），支持 mode 标记 |
| `constraint.py` | 工作空间边界校验、Z 轴动态安全高度、约束圆计算 |
| `axis_align.py` | 从 ObjectPose 三轴计算旋转代价最小的对齐轴 |
| `task_parser.py` | 解析 VLM JSON：acts 列表、objs 字典 |

## 待实现细节

- [ ] `/arm_cmd` msg 定义（PoseStamped + mode: track/goto）
- [ ] `/executor/task_json` msg 定义
- [ ] `/executor/state` msg 定义（状态+当前act+错误信息）
- [ ] ur_rtde_control Topic 订阅代码
- [ ] vlm_engine ActionClient → Topic 改造
- [ ] gripper_pkg init release
- [ ] 约束圆半径默认值确认（从 Robotiq 2F-140 物理尺寸计算）
- [ ] 工作空间 8 角点配置方式（YAML 参数）
- [ ] moveTo Z 轴动态下限的线性插值参数
- [ ] 抢占时 acts 队列清空的清理逻辑
- [ ] 物体丢失判定（kalman predictor 多长时间没更新？）
- [ ] gohome 位姿来源（YAML 配置 / 参数）
