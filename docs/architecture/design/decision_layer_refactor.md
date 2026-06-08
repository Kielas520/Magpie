# 决策层重构：放弃 Action，改用 Topic/直连

> 状态：设计阶段
> 日期：2026-06-08

## 问题

当前决策层依赖两层 Action 级联：

```
vlm_engine ──Action──▶ /action_executor/execute ──Action──▶ /execute_pose ──RTDE──▶ UR5
```

每个 Action 都是完整的 Goal → Accept → Feedback → Result 三次握手，涉及 ROS 序列化/DDS/Executor 调度。更致命的是 **同步阻塞嵌套**：`action_executor_node` 等 `/execute_pose` 结果返回才发下一个动作（grip），导致整个任务串行阻塞。

详见 `docs/architecture/trouble/tracking_defect_analysis.md` "架构根源：层级 Action 嵌套" 一节。

| | 当前（Action 嵌套） | 目标（Topic/直连） |
|---|---|---|
| 通信模式 | 请求-响应（事务型） | 发布-订阅（流式） |
| moveTo 跟踪 | 每帧一次 Action goal（阻塞发） | 30-50Hz servoL 位姿流 |
| 动作衔接 | 等 Action succeed 再发下一个 | motion blend，自动过渡 |
| 延迟来源 | Action 握手 + DDS + isSteady×5 | 仅网络传输 |

## 改动范围

| 包 | 改动程度 | 内容 |
|---|---------|------|
| **action_executor_pkg** | **重写** | 决策循环从 ActionServer/ActionClient 改为 Topic/直连 RTDE |
| **vlm_engine_pkg** | **接口变更** | ActionClient → Service/Topic 触发任务 |
| **ur_rtde_control_pkg** | **待定** | 两种方案：① 改为 Topic 订阅位姿 ② 被 action_executor 绕过直调 RTDE |

**不需要改**：
- `object_pose_pkg`、`kalman_predictor`：已有 Topic 输出，模式正确
- `gripper_pkg`：已有 Topic `/gripper`，模式正确
- `tracking_pkg`：已间接通过 Topic 链接入

## 当前通信全景

```
                    ┌──────────────────────────────────┐
                    │        action_executor_pkg        │
                    │  ┌──────────────────────────────┐ │
  vlm_engine ────Action──▶ /action_executor/execute   │ │
                    │  │  action_executor_node.py     │ │
                    │  │  (上层：任务编排，动作串行)    │ │
                    │  └──────────┬───────────────────┘ │
                    │             │                      │
                    │  ┌──────────▼───────────────────┐ │
                    │  │  atomic_actions.py            │ │
                    │  │  (下层：位姿计算，replan策略)  │ │
                    │  └──────────┬───────────────────┘ │
                    │             │                      │
                    │      ActionClient                  │
                    │             │                      │
                    │    Topic: /gripper (Bool)          │
                    └─────────────┼──────────────────────┘
                                  │
  kalman_predictor ──Topic──▶ /execute_pose ──Action──▶ ur_rtde_control
  (/object_pose/predicted)
                         Topic ▶ /object_pose/target ◀── object_pose_pkg
                                                             ▲
                                                        Topic │
                                                       tracking_pkg
```

## 目标架构

```
  vlm_engine ──Service──▶ action_executor (触发任务)
                                │
                    ┌───────────┼───────────┐
                    ▼           ▼           ▼
                moveTo       grip       release
                    │           │           │
                    ▼           │           │
              Topic: /arm_cmd   │           │
              (高频位姿流)      │           │
                    │           ▼           ▼
                    │    Topic: /gripper (Bool)
                    │
                    ▼
              ur_rtde_control  或  直连 RTDE servoL/moveL
              (订阅 /arm_cmd)
```

关键变化：
- **vlm_engine → action_executor**：Action 改为 Service（或直接函数调用），VLM 只负责触发，不等待执行结果（fire-and-forget + 异步回调通知）
- **action_executor → UR5**：Action 改为高频 Topic（30-50Hz），直接流式下发位姿，支持 servoL 连续伺服
- **动作衔接**：不再等上一个动作 succeed 才发下一个；moveTo 到位 → 立刻平滑过渡 grip 轨迹

## 待决策项

1. **RTDE 接入方式**：action_executor 直连 RTDE（省一层通信）vs 保留 ur_rtde_control 但改为 Topic 订阅（保持模块边界）
   - 直连方案：action_executor 需要引入 RTDE 库 + TF 发布 + joint_states 发布逻辑（当前 ur_rtde_control 的职责）
   - Topic 方案：ur_rtde_control 改订阅 `/arm_cmd`（PoseStamped 流），内部跑 servoL，保留现有 TF/joint_states 发布

2. **vlm_engine 重新接入**：Service（同步等待 task 完成）vs 纯 Topic（fire-and-forget + 异步回调 Result topic）
   - Service 方案简单但仍是事务型（适合 wait-for-completion 场景）
   - Topic 方案解耦但需额外 result topic 和 session_id 关联

3. **moveTo 跟踪策略**：servoL（速度伺服，适合动态跟踪）vs 高频 moveL（绝对位姿，UR5 内部 blend）
   - servoL 直接跟物体，无停-启开销
   - moveL 更安全但需要 blend 参数避免停顿

## 风险点

- 直连 RTDE 后 TF/joint_states 发布不能丢失（影响其他节点）
- 高频位姿下发需要限流，防止网络拥塞
- 多任务并发需要排队/限流机制（当前 ActionServer 自带队列保护）
