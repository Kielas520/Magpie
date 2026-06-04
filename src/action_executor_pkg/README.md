# action_executor_pkg

动作执行引擎 — VLM 上层智能与机械臂底层控制之间的中间层，解析 VLM 任务 JSON，将高层次动作描述转换为机械臂运动指令。

## Overview

`action_executor_pkg` 接收 VLM 输出的任务 JSON (`acts` + `objs`)，通过动作类型注册表将字符串映射到具体执行器，顺序调度执行。核心设计包含 TaskContext (感知+运动+夹爪接口+状态)、ExecutorRegistry (动作名→执行器类)、顺序调度循环。支持 `moveTo`(视觉伺服+动态重规划)、`grip`(下探抓取)、`release`(张开回零) 三种原子动作。

## Dependencies

- ROS: `rclpy`, `magpie_interfaces`, `geometry_msgs`, `tf2_ros`
- Python: `numpy`

## Interfaces

| Topic/Service/Action | Type | Direction | Description |
|----------------------|------|-----------|-------------|
| `/action_executor/execute` | `ExecuteTaskSequence` (action) | Server | 接收任务 JSON，按序执行动作序列 |
| `/execute_pose` | `ExecutePose` (action) | Client | 发送目标位姿给机械臂控制节点 |
| `/gripper` | `std_msgs/Bool` | Pub | True=闭合, False=张开 |
| `/object_pose/target` | `ObjectPoseArray` | Sub | 物体位姿 (内部 ObjectPoseManager) |
| TF `base_link→right_arm_flange_link` | TF | Query | 获取当前末端位姿 |

## Usage

```bash
ros2 run action_executor_pkg action_executor_node

# 测试
ros2 action send_goal /action_executor/execute magpie_interfaces/action/ExecuteTaskSequence \
  "{task_json: '{\"acts\": [[\"moveTo\", \"red_cup\"]], \"objs\": {\"red_cup\": [248, 497, 383, 912]}}'}"
```

## 支持的动作

| 动作 | 说明 | 实现要点 |
|------|------|----------|
| `moveTo` | 移动到物体上方悬停 | 远场视觉伺服 + 近场锁定 + 动态重规划 |
| `grip` | 抓取物体 | 张开夹爪 → 下探到物体 z-0.13m → 闭合 → 上抬 |
| `release` | 释放物体 | 张开夹爪 → 上抬 → 回初始位姿 |

## Key Parameters

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `move_to_z_offset` | 0.12 m | 悬停高度偏移 |
| `move_to_replan_pos_thresh` | 0.04 m | 重规划阈值 |
| `move_to_lock_xy_thresh` | 0.08 m | 近场锁定距离 |
| `move_to_tracking_timeout_sec` | 8.0 s | moveTo 总超时 |
| `action_timeout_sec` | 20.0 s | /execute_pose 超时 |

## Key Files

```
action_executor_pkg/
├── action_executor_pkg/
│   ├── action_executor_node.py    # 主节点
│   ├── object_pose_manager.py     # 物体位姿缓存管理器
│   ├── executors/
│   │   └── atomic_actions.py      # 原子动作实现 (核心)
│   └── test_*.py
```
