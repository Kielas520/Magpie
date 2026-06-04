# ruckig_pkg — Ruckig 轨迹规划（UR 机械臂）

## 概述

`ruckig_pkg` 使用 **Ruckig 在线轨迹生成库**为 UR 系列机械臂生成平滑的末端轨迹，通过 MoveIt Servo 的 forward_position_controller 控制机械臂运动。

## 基础信息

| 项目 | 说明 |
|------|------|
| 构建类型 | `ament_python` |
| Python 依赖 | `ruckig`, `numpy`, `scipy` |
| ROS 依赖 | `rclpy`, `geometry_msgs`, `tf2_ros`, `moveit_msgs` |
| 支持机器人 | UR5/UR5e |

## 分层架构

```
┌──────────────────────────────────────────────┐
│  ROS 通信层 (ruckig_pose_trajectory_node.py) │
│  话题收发、参数管理、TF 查询、消息发布          │
├──────────────────────────────────────────────┤
│  Action 桥接层 (execute_pose_action_node.py)  │
│  /execute_pose Action ↔ 底层规划节点           │
├──────────────────────────────────────────────┤
│  算法层 (ruckig_planner.py)                  │
│  纯数学计算，不依赖 ROS                        │
└──────────────────────────────────────────────┘
```

## 文件结构

```
ruckig_pkg/
├── ruckig_pkg/
│   ├── ruckig_planner.py              # 6DOF Ruckig 规划器（算法层）
│   ├── ruckig_position_planner.py     # 3DOF 纯位置规划器
│   ├── ruckig_pose_trajectory_node.py # 6DOF 轨迹插值节点 (RTJ_node)
│   ├── ruckig_position_node.py        # 3DOF 位置插值节点（带 CSV 日志）
│   ├── execute_pose_action_node.py    # /execute_pose Action 桥接（6DOF）
│   ├── execute_position_action_node.py # /execute_pose Action 桥接（3DOF）
│   ├── ee_tf.py                       # 末端速度发布节点
│   ├── ur_init_pose_node.py           # UR 初始位姿设置
│   └── test_publisher.py              # 测试发布节点
```

## 可执行节点

| 可执行名 | 说明 | 适用场景 |
|----------|------|----------|
| `ruckig_pose_trajectory_node` | 6DOF 轨迹插值 | 需要同时控制位置和姿态 |
| `ruckig_position_node` | 3DOF 纯位置插值 | 只需控制 XYZ |
| `execute_pose_action_node` | /execute_pose ActionServer (6DOF) | 接入Magpie上层系统 |
| `execute_position_action_node` | /execute_pose ActionServer (3DOF) | 纯位置控制版本 |
| `ee_velocity_publisher` | 末端速度发布 | 监控用 |
| `ur_init_pose_node` | 移动 UR 到初始位姿 | 启动初始化 |

## 核心话题

| 话题 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `/target_ee_pose` | 订阅 | `PoseStamped` | 目标末端位姿 |
| `/next_ee_pose` | 发布 | `PoseStamped` | 当前插值位姿 |
| `/servo_node/delta_twist_cmds` | 发布 | `TwistStamped` | 发给 UR Servo 的速度指令 |
| `/interpolated_ee_trajectory_path` | 发布 | `nav_msgs/Path` | RViz 路径可视化 |
| `/execute_pose` | ActionServer | `ExecutePose` | Magpie标准接口 |
| `/reset_current_ee_pose` | 订阅 | `PoseStamped` | 重置规划器起点（3DOF 版本） |

## RuckigPlanner 算法层

### TrajectoryWrapper
- 封装 Ruckig `Trajectory` 对象
- 提供 `at_time(t)` 接口获取任意时刻的 (position, velocity, acceleration)

### RuckigPlanner 核心循环
```
1. 从 param_queue 获取新目标 → 设置 Ruckig 输入
2. ruckig.update(input, output) 在线计算
3. 对 RPY 角度做最短路径展开
4. 结果放入 servo_queue → 通信层消费
5. 维持 control_cycle 周期精度
```

### 6DOF 默认限速
| 参数 | 默认值 |
|------|--------|
| max_velocity | [5.0] × 6 |
| max_acceleration | [3.0] × 6 |
| max_jerk | [6.0] × 6 |
| control_cycle | 0.001 s |
| velocity_scale_factor | 2.5 |

## UR 启动流程（脚本: scripts/ur_launch.sh）

```
1. ros2 launch ur_robot_driver ur_control.launch.py
2. ros2 launch ur_moveit_config ur_moveit.launch.py launch_servo:=true
3. ros2 control switch_controllers
     --deactivate scaled_joint_trajectory_controller
     --activate forward_position_controller
4. ros2 service call /servo_node/start_servo std_srvs/srv/Trigger
5. ros2 run ruckig_pkg ruckig_position_node        # 启动轨迹节点
6. ros2 run ruckig_pkg execute_position_action_node  # 启动 Action 桥接
```

## servo_node 不在本项目——来自外部包

`ruckig_position_node` 发布速度指令到 `/servo_node/delta_twist_cmds`，但 **`servo_node` 本身不在本项目代码中**。它是 MoveIt2 的 `moveit_servo` 包提供的节点，通过 `ur_moveit_config` 的 launch 文件启动。

| 组件 | 所属 | 安装方式 |
|------|------|----------|
| `ruckig_position_node` | 本项目 `ruckig_pkg` | `colcon build` |
| `servo_node` | 外部包 `moveit_servo` | `apt install ros-humble-moveit-servo` |
| `ur_moveit_config` | 外部包 | `apt install ros-humble-ur-moveit-config` |
| `ur_robot_driver` | 外部包 | `apt install ros-humble-ur-robot-driver` |

## 完整数据流（横跨本项目 + 外部包）

```
[本项目] execute_position_action_node
  │ /execute_pose ActionServer
  │ 收到 PoseStamped → 发布 /target_ee_pose → 订阅 /next_ee_pose 等收敛
  ▼
[本项目] ruckig_position_node (= RTJ_node 的 3DOF 版本)
  │ 订阅 /target_ee_pose → RuckigPlanner → 每 0.01s 输出插值点
  │ 发布 /next_ee_pose (PoseStamped)                          ← execute_position_action_node 用来判断收敛
  │ 发布 /servo_node/delta_twist_cmds (TwistStamped)          ← servo_node 消费
  │ 发布 /interpolated_ee_trajectory_path (Path)              ← RViz 可视化
  ▼
【外部包】servo_node (moveit_servo, 由 ur_moveit_config 拉起)
  │ 订阅 /servo_node/delta_twist_cmds
  │ 把末端笛卡尔速度 → 关节速度
  │ 发布 /forward_position_controller/commands
  ▼
【外部包】forward_position_controller (ros2_control)
  ▼
【外部包】ur_robot_driver → Ethernet → UR 机械臂本体
```

### 消费链路追踪

`ruckig_position_node.py` 内部用 `queue.Queue` 连接规划器线程和控制回调：

```
RuckigPositionPlanner 线程 (run_loop, dt=0.01s)
  │ ruckig.update() → (pos, vel, acc)
  │ output_trajectory_queue.put_nowait({"position": [...], "velocity": [...], ...})
  ▼
_control_loop_cb (ROS timer, 0.01s)
  │ state = output_trajectory_queue.get_nowait()
  │ → 发布 /next_ee_pose (PoseStamped)
  │ → 发布 /servo_node/delta_twist_cmds (TwistStamped, vel × velocity_scale_factor)
```

同一个 `Queue` 对象在第 86 行创建、第 209 行传给 planner、第 275 行在 timer 回调中消费。两个线程，一个队列。

## Piper vs UR 复杂度对比

| | Piper | UR |
|------|-------|-----|
| 需要外部系统包 | 0 | 3 |
| IK 在哪 | piper_sdk 黑盒 | ur_robot_driver 内部 |
| 轨迹插值在哪 | piper_sdk 黑盒 | ruckig_pkg（本项目） |
| 控制器切换 | 自动（MotionCtrl_2） | 手动（ros2 control switch_controllers） |
| Servo 启动 | 自动（_enable_arm） | 手动（/servo_node/start_servo） |
| 启动命令数 | 1 行 ros2 run | 4 个 launch/run + 2 个 service call |
| 通信 | CAN 总线 | Ethernet + ROS 2 topics |
| 自动化程度 | 全自动 | 需手动操作多步 |
| 实现行数 | ~550 行（piper_control_node.py） | ~450 行（ruckig_position_node）+ ~330 行（execute_position_action_node）+ ~250 行（ruckig_position_planner） |

> **本质区别**：Piper SDK 一口包了 IK + 轨迹插值 + 控制，`piper_control_node` 一次 `EndPoseCtrl` 全搞定。UR 方案把这件事拆成三段，分属三个不同团队维护的包。`ruckig_pkg` 只负责轨迹插值这一环——它把目标位姿算出平滑的中间过渡点，速度指令发给 servo_node，由 servo_node 去驱动机械臂。

## execute_pose_action_node 桥接逻辑

```
1. 收到 ExecutePose Goal → 发布 target_ee_pose
2. 订阅 next_ee_pose，检查当前位置与目标的距离
3. 距离 < position_tolerance → 返回成功
4. 超时 → 返回失败
```
