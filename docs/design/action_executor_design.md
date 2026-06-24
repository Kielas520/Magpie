# Action Executor 架构设计（已归档）

> **此架构已被 `global_planner_pkg` (Topic 驱动) 取代。**
> 当前系统使用纯 Topic 通信，无 ROS Action。
> 参考：[new_planner_design.md](new_planner_design.md) | [bringup.md](../startup/bringup.md)

连接 VLM 模型输出(JSON)和机械臂控制的关键中间层，解析 VLM 生成的 JSON 指令，根据动作类型执行相应的机械臂操作，并通过订阅物体位姿 topic 获取目标物体的三维坐标。

## 系统架构

```
VLM Engine (vlm_robot_node)
  │ JSON 响应 {acts, objs}
  ▼
Action Executor
  │ 解析 JSON，顺序调度执行器, 发布 /gripper
  ├─ /object_pose/target (ObjectPoseArray)  → ObjectPoseManager 缓存
  ├─ /execute_pose (Action)                 → 机械臂控制
  └─ /gripper (Bool)                        → 夹爪控制
```

### 数据流

输入: VLM JSON，如:
```json
{
  "say": "目标物体为红色杯子",
  "task": "移动到红色杯子",
  "acts": [["moveTo", "red_cup"]],
  "objs": {"red_cup": [248, 497, 383, 912]}
}
```

处理: 解析 acts → 匹配动作类型 → 查询 ObjectPoseManager 获取位姿 → 调整位姿 → 调用 Action 执行

### 核心组件

- **ActionExecutorNode**: 接收 VLM JSON，解析动作序列，协调执行器，管理状态
- **ObjectPoseManager**: 订阅 `/object_pose/target`，维护 `{物体名: PoseStamped}` 缓存，提供 `get_pose(name)` 和 `wait_for_pose(name, timeout)` 查询接口
- **TaskContext**: world_model(感知), motion_interface(运动), gripper_interface(夹爪), state(当前是否持有物体等)
- **执行器注册表**: `"moveTo"`→MoveToExecutor, `"grip"`→GripExecutor, `"release"`→ReleaseExecutor 等

### 执行器类型

| 执行器 | 功能 | 输入 |
|--------|------|------|
| MoveToExecutor | 移动到物体上方(支持动态追踪) | object_name |
| GripExecutor | 张开夹爪 → 下探 → 闭合 → 抬升 | object_name |
| ReleaseExecutor | 张开夹爪 → 随机抬升 → 回初始位姿 | 无 |
| MoveOutExecutor | 将物体从当前位置移出 | object_name |
| CleanExecutor | 清洁操作 | 污渍位置+用具 |
| HandOverExecutor | 将物体交接给用户 | 无 |

### moveTo 视觉伺服逻辑

- **远场**(XY距离 > lock_xy_thresh): 持续查询位姿→非阻塞发送目标→位姿变化超 replan_pos_thresh 则取消旧 goal 发送新 goal
- **近场锁定**(XY < lock_xy_thresh 或 Z < obj_z + lock_z_margin): 锁定最后可信位姿→发送最终悬停位姿

### 状态机

```
IDLE → PARSING → EXECUTING → WAITING_POSE → MOVING → GRIPPING → ...
   ↓       ↓          ↓           ↓          ↓        ↓
 ERROR   ERROR     TIMEOUT     ERROR      ERROR    ERROR
   ↓       ↓          ↓           ↓          ↓        ↓
 IDLE    IDLE       IDLE        IDLE       IDLE     IDLE
```

## 关键参数

| 参数 | 默认值 | 说明 |
|------|--------|------|
| move_to_z_offset | 0.12 m | 悬停高度偏移 |
| move_to_x_offset | -0.05 m | X 轴偏移 |
| move_to_y_offset | 0.02 m | Y 轴偏移 |
| action_timeout_sec | 20.0 s | /execute_pose 超时 |
| move_to_tracking_timeout_sec | 8.0 s | moveTo 总超时 |
| move_to_replan_pos_thresh | 0.04 m | 重规划阈值 |
| move_to_lock_xy_thresh | 0.08 m | 近场锁定距离 |
| move_to_lock_z_margin | 0.10 m | Z 轴锁定余量 |
| move_to_pose_jump_reject | 0.08 m | 位姿跳变拒绝阈值 |
| pose_wait_timeout_sec | 3.0 s | 等待位姿超时 |
| gripper_cmd_delay_sec | 1.0 s | 夹爪指令延迟 |

## ROS 接口

- **ActionServer** `/action_executor/execute` (ExecuteTaskSequence): 接收任务 JSON，按序执行动作序列
- **ActionClient** `/execute_pose` (ExecutePose): 发送目标位姿给机械臂控制节点
- **Pub** `/gripper` (Bool): True=闭合, False=张开

## 文件结构

```
action_executor_pkg/
├── action_executor_node.py      # 主节点 (ActionExecutorNode)
├── object_pose_manager.py       # 物体位姿管理器
├── executors/atomic_actions.py  # 原子动作实现 (核心)
└── test_*.py
```

## 使用

```bash
ros2 run action_executor_pkg action_executor_node

# 测试
ros2 action send_goal /action_executor/execute magpie_interfaces/action/ExecuteTaskSequence \
  "{task_json: '{\"acts\": [[\"moveTo\", \"red_cup\"]], \"objs\": {\"red_cup\": [248, 497, 383, 912]}}'}"
```

## 注意事项

- **物体名称匹配**: 优先精确匹配，支持模糊匹配(Levenshtein 距离)，维护名称映射表
- **位姿调整**: moveTo 移动到物体上方 +10cm；grip 移动到物体中心再下降抓取
- **并发控制**: 动作序列串行执行
- **错误处理**: 位姿获取失败重试或报错；机械臂失败根据错误类型决定是否重试；超时取消当前动作
- **末端位姿获取**: 通过 TF 查询 `base_link → right_arm_flange_link` 获取当前末端位姿
