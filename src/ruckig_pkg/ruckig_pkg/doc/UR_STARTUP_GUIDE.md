# UR 机械臂 + Ruckig Servo 控制 启动指南

## 概述

本文档记录了使用 MoveIt Servo + Ruckig 轨迹规划控制 UR 机械臂的完整启动流程。

控制链路如下：

```
Ruckig 节点 → /servo_node/delta_twist_cmds → MoveIt Servo → /forward_position_controller/commands → UR 机器人
```

## 启动步骤

### 第一步：启动 UR 机器人驱动

```bash
ros2 launch ur_robot_driver ur_control.launch.py ur_type:=ur5e robot_ip:=<你的机器人IP>
```

> 根据实际机器人型号替换 `ur5e`，填入真实的 `robot_ip`。

### 第二步：启动 MoveIt + Servo

```bash
ros2 launch ur_moveit_config ur_moveit.launch.py ur_type:=ur5e launch_servo:=true
```

关键参数：
- `ur_type:=ur5e` — 机器人型号
- `launch_servo:=true` — 同时启动 Servo 节点（默认即为 true）

### 第三步：切换 Controller 类型

Servo 需要 `forward_position_controller`，而 UR 驱动默认激活的是 `scaled_joint_trajectory_controller`，两者会争抢关节位置接口，需要切换：

```bash
ros2 control switch_controllers \
  --deactivate scaled_joint_trajectory_controller \
  --activate forward_position_controller
```

验证 controller 状态：

```bash
ros2 control list_controllers
```

正确状态应为：

| Controller | 状态 |
|---|---|
| `forward_position_controller` | **active** |
| `scaled_joint_trajectory_controller` | **inactive** |

> **注意**：切换后 UR 驱动的 `controller_stopper_node` 可能会报 `Resource conflict` 错误，这是因为它尝试自动激活 `scaled_joint_trajectory_controller` 但接口已被占用。**此错误可以忽略，不影响 Servo 使用。**

### 第四步：启动 Servo 服务

Servo 节点启动后默认处于待机状态，需要手动调用服务激活：

```bash
ros2 service call /servo_node/start_servo std_srvs/srv/Trigger
```

成功后会返回 `success: True`。

### 第五步：启动 Ruckig 轨迹规划节点

```bash
ros2 launch ruckig_pkg ruckig_pose_trajectory.launch.py
```

节点会自动从 TF 树获取当前末端位姿（`base_link` → `tool0`），无需手动设置初始位姿。

### 第六步：发送目标位姿

```bash
ros2 topic pub --once /target_ee_pose geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: 'base_link'}, \
   pose: {position: {x: 0.6, y: 0.1, z: 0.4}, \
          orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}}"
```

## Servo 服务控制

| 操作 | 命令 |
|---|---|
| 启动 | `ros2 service call /servo_node/start_servo std_srvs/srv/Trigger` |
| 暂停 | `ros2 service call /servo_node/pause_servo std_srvs/srv/Trigger` |
| 恢复 | `ros2 service call /servo_node/unpause_servo std_srvs/srv/Trigger` |
| 停止 | `ros2 service call /servo_node/stop_servo std_srvs/srv/Trigger` |
| 重置状态 | `ros2 service call /servo_node/reset_servo_status std_srvs/srv/Trigger` |

## 常用诊断命令

```bash
# 查看所有 controller 状态
ros2 control list_controllers

# 确认 Servo 节点在运行
ros2 node list | grep servo

# 查看 Servo 相关服务
ros2 service list | grep servo

# 查看当前末端位姿
ros2 run tf2_ros tf2_echo base_link tool0

# 监听 Servo 速度命令频率
ros2 topic hz /servo_node/delta_twist_cmds

# 监听关节位置命令频率
ros2 topic hz /forward_position_controller/commands
```

## 关于 ur_init_pose 节点

`ur_init_pose_node` 默认使用 `scaled_joint_trajectory_controller` 发送关节轨迹。当 `forward_position_controller` 已激活时，`scaled_joint_trajectory_controller` 处于 inactive 状态，init pose 节点将无法工作。

**解决方案**：跳过 init pose 步骤，直接启动 Ruckig 轨迹规划节点（会自动从 TF 获取当前位姿）。

## 快速启动脚本参考

```bash
#!/bin/bash
# === 终端 1: UR 驱动 ===
ros2 launch ur_robot_driver ur_control.launch.py ur_type:=ur5e robot_ip:=<IP>

# === 终端 2: MoveIt + Servo ===
ros2 launch ur_moveit_config ur_moveit.launch.py ur_type:=ur5e launch_servo:=true

# === 终端 3: 切换 Controller + 启动 Servo + 启动 Ruckig ===
ros2 control switch_controllers \
  --deactivate scaled_joint_trajectory_controller \
  --activate forward_position_controller

ros2 service call /servo_node/start_servo std_srvs/srv/Trigger

ros2 launch ruckig_pkg ruckig_pose_trajectory.launch.py
```
