# action_executor_pkg — 动作执行引擎

## 概述

`action_executor_pkg` 是 VLM 上层智能与机械臂底层控制之间的**中间层**。它解析 VLM 输出的任务 JSON，将高层次的动作描述转换为实际的机械臂运动指令，并协调物体会话管理。

## 基础信息

| 项目 | 说明 |
|------|------|
| 构建类型 | `ament_python` |
| ROS 依赖 | `rclpy`, `magpie_interfaces`, `geometry_msgs`, `tf2_ros` |
| 启动入口 | `ros2 run action_executor_pkg action_executor_node` |

## 文件结构

```
action_executor_pkg/
├── action_executor_pkg/
│   ├── action_executor_node.py    # 主节点 (ActionExecutorNode, 373行)
│   ├── object_pose_manager.py     # 物体位姿管理器
│   ├── executors/
│   │   └── atomic_actions.py      # 原子动作实现 (755行，核心文件)
│   ├── test_action_executor.py
│   ├── test_action_node.py
│   └── test_object_pose_manager.py
```

## 核心节点：ActionExecutorNode

### ActionServer（提供）
| Action | 说明 |
|--------|------|
| `/action_executor/execute` | 接收任务 JSON，按序执行动作序列 |

### ActionClient（调用）
| Action | 说明 |
|--------|------|
| `/execute_pose` | 发送具体目标位姿给机械臂控制节点 |

### 发布
| 话题 | 类型 | 说明 |
|------|------|------|
| `/gripper` | `std_msgs/Bool` | True=闭合, False=张开 |

## 支持的动作类型

| 动作 | 说明 | 实现要点 |
|------|------|----------|
| `moveTo` | 移动到物体上方悬停 | 视觉伺服 + 远近场判断 + 动态重规划 |
| `grip` | 抓取物体 | 先张开夹爪 → 下探到物体高度 → 闭合 → 抬升 |
| `release` | 释放物体 | 张开夹爪 → 抬升 → 返回初始位姿 |

## moveTo 视觉伺服逻辑

```
远场阶段 (XY距离 > lock_xy_thresh)：
  ├─ 持续查询物体位姿 (从 object_pose_pkg)
  ├─ 非阻塞发送目标位姿到 /execute_pose
  ├─ 物体位姿变化超过 replan_pos_thresh → 取消旧 goal，发送新 goal
  └─ 过滤位姿跳变 (jump > move_to_pose_jump_reject)

近场锁定 (XY距离 < lock_xy_thresh 或 Z < obj_z + lock_z_margin)：
  ├─ 锁定最后可信位姿
  ├─ 取消正在执行的运动
  └─ 发送最终悬停位姿（物体位姿+偏移量）
```

## 关键参数

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `move_to_z_offset` | 0.12 m | 悬停高度偏移 |
| `move_to_x_offset` | -0.05 m | X 轴偏移 |
| `move_to_y_offset` | 0.02 m | Y 轴偏移 |
| `action_timeout_sec` | 20.0 s | /execute_pose 超时 |
| `move_to_tracking_timeout_sec` | 8.0 s | moveTo 总超时 |
| `move_to_replan_pos_thresh` | 0.04 m | 重规划阈值 |
| `move_to_lock_xy_thresh` | 0.08 m | 近场 XY 锁定距离 |
| `move_to_lock_z_margin` | 0.10 m | Z 轴锁定余量 |
| `move_to_pose_jump_reject` | 0.08 m | 位姿跳变拒绝阈值 |
| `move_to_final_hover_timeout_sec` | 6.0 s | 最终悬停超时 |
| `pose_wait_timeout_sec` | 3.0 s | 等待位姿超时 |
| `gripper_cmd_delay_sec` | 1.0 s | 夹爪指令延迟 |
| `ee_down_orientation` | 四元数 | 末端"朝下"的固定姿态 |

## ObjectPoseManager

- 订阅 `/object_pose/target` 话题
- 维护物体名 → PoseStamped 的缓存字典
- 提供 `get_pose(name)` 查询接口
- 提供 `wait_for_pose(name, timeout)` 阻塞等待版本
- 支持位姿超时过期（pose_timeout_sec）

## 末端位姿获取

`action_executor_node` 通过 **TF 查询** `base_link → right_arm_flange_link` 获取当前末端位姿，用于：
- 远近场距离判断
- grip 动作的姿态保持

> TODO: 后续需要更换为更快的方式获取末端位姿
