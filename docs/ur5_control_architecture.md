# UR5 控制架构与 Action 执行流程

## 数据流全景

```
ActionExecutor (action_executor_node)
  │
  │  调用 ActionClient 发送 ExecutePose Goal (PoseStamped)
  ▼
/execute_pose  (Action Server, 由 ur5_ik_adapter_node 提供)
  │
  │  numerical IK: PoseStamped → 6 关节角度 (~0.1ms)
  │
  │  调用 FollowJointTrajectory ActionClient
  ▼
/scaled_joint_trajectory_controller/follow_joint_trajectory
  │
  │  ros2_control 硬件接口 (关节轨迹插值 + 速度缩放)
  ▼
UR5 实体机器人
```

> **注**: 原 Ruckig + MoveIt Servo + forward_position_controller 链路已废弃，
> 替换为更简单可靠的 ur5_ik_adapter_node → scaled_joint_trajectory_controller。

## 各节点职责

| 节点 | 包 | 输入 | 输出 | 作用 |
|------|-----|------|------|------|
| `action_executor_node` | action_executor_pkg | `/action_executor/execute` Action (VLM JSON) | `/execute_pose` Action, `/gripper` topic | 解析 VLM 任务序列，执行 moveTo/grip/release |
| `ur5_ik_adapter_node` | ruckig_pkg | `/execute_pose` Action (PoseStamped) | FollowJointTrajectory Action | Numerical IK + Action 桥接 |
| UR Driver | ur_robot_driver | ros2_control (scaled_joint_trajectory_controller) | UR5 机器人 | 硬件通信，关节轨迹执行 |

## Action 执行流程详解

### Action 协议基本概念

Action 是**Client-Server 一对一协议**，流程为：

```
ActionClient                    ActionServer
    │                                │
    ├── 发送 Goal ──────────────────►│ 收到 Goal
    │                                │ 开始执行...
    │◄── Feedback (持续) ────────────│ 发布进度
    │◄── Result (最终) ──────────────│ 完成/失败
```

### 本系统中的 Client/Server 关系

- **ActionClient**：`action_executor_node` 在 `atomic_actions.py:224-282` 调用 `call_execute_pose_action()`
- **ActionServer**：`execute_pose_action_node` 在 ruckig_pkg 中提供 `/execute_pose`

### 详细时序

```
action_executor_node (Client)                execute_pose_action_node (Server)
═════════════════════════════                ═══════════════════════════════════
1. wait_for_server()                         (已启动，监听 /execute_pose)
2. send_goal(goal)                     ──►  3. goal_callback → ACCEPT
4. 等待 goal_handle.accepted           ◄──  
5. 等待 get_result_async()                    6. execute_callback()
                                                  │
                                                  ├─ publish target_pose → target_ee_pose topic
                                                  │    被 RTJ_node 订阅，开始规划轨迹
                                                  │
                                                  ├─ 循环监听 next_ee_pose topic
                                                  │  (Ruckig 输出的当前插值位姿)
                                                  │
                                                  ├─ 计算 dist(current_pose, target_pose)
                                                  │  如果 dist < tolerance → 成功
                                                  │  如果超时 → 失败
                                                  │
                                                  ├─ 持续发 Feedback (progress, time_remaining)
                                                  │
                                                  └─ goal_handle.succeed() 或 abort()

7. result_future 完成                    ◄──  
8. 返回 True/False
```

## 关键结论

1. **IK 由 ur5_ik_adapter_node 完成**：基于数值 Jacobian 的阻尼最小二乘法，精度 < 1µm，耗时 < 1ms。

2. **关节轨迹执行由 scaled_joint_trajectory_controller 完成**：UR 驱动自带，启动即激活，支持速率缩放。

3. **无需额外的逆解/轨迹节点**：原 Ruckig + MoveIt Servo 链路已移除。

4. **完成判断**：ur5_ik_adapter_node 通过 FollowJointTrajectory Action 的 result 判断轨迹是否完成。

## 相关文件索引

- `src/action_executor_pkg/action_executor_pkg/executors/atomic_actions.py` — 核心运动逻辑
- `src/action_executor_pkg/action_executor_pkg/action_executor_node.py` — 主调度节点
- `src/ruckig_pkg/ruckig_pkg/ur5_ik_adapter_node.py` — Numerical IK + Action 桥接
- `src/magpie_interfaces/action/ExecutePose.action` — ExecutePose Action 定义
- `src/bringup/launch/full_pipeline_ur5.launch.py` — UR5 全管线启动文件
- `docs/ur5_control.md` — UR5 控制文档 (关节轨迹/笛卡尔测试命令)
