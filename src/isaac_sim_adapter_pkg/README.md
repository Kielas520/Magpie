# Isaac Sim Adapter Package

Isaac Sim 与 ROS2 的桥接包，用于将 `ruckig_pkg` 和 `moveit_servo` 与 Isaac Sim 仿真环境集成。

## 📋 概述

本包提供了以下功能：

1. **Isaac Sim 桥接节点**：处理 `sensor_msgs/JointState` 消息的双向转换
2. **ros2_control 硬件接口**（待实现）：连接 MoveIt 和 Isaac Sim
3. **TF 发布节点**（待实现）：从关节状态计算并发布 TF 树

## 🔍 Isaac Sim 接口

Isaac Sim 暴露两个标准话题：

- **`/joint_command`** (订阅者)：接收 `sensor_msgs/JointState` 命令
  - 包含 `position[]`, `velocity[]`, `effort[]` 字段
  - 我们发布到此话题来控制机械臂

- **`/joint_states`** (发布者)：发布 `sensor_msgs/JointState` 状态
  - 包含 `name[]`, `position[]`, `velocity[]`, `effort[]` 字段
  - 我们订阅此话题获取当前关节状态

## 🚀 快速开始

### 1. 构建包

```bash
cd ~/baige_ws_test
colcon build --packages-select isaac_sim_adapter_pkg
source install/setup.bash
```

### 2. 启动桥接节点

#### 方案 B：MoveIt Servo 到 Isaac Sim（推荐）

```bash
# 基础启动（自动检测关节名称）
ros2 launch isaac_sim_adapter_pkg moveit_servo_isaac.launch.py

# 指定控制器话题（如果 moveit_servo 使用不同的控制器）
ros2 launch isaac_sim_adapter_pkg moveit_servo_isaac.launch.py \
  controller_command_topic:=/joint_trajectory_controller/joint_trajectory

# 指定控制模式（position, velocity, both）
ros2 launch isaac_sim_adapter_pkg moveit_servo_isaac.launch.py \
  control_mode:=position \
  publish_rate:=100.0
```

#### 基础桥接节点（方案 A，备选）

```bash
# 基础启动（自动检测关节名称）
ros2 launch isaac_sim_adapter_pkg isaac_sim_bridge.launch.py

# 指定关节名称
ros2 launch isaac_sim_adapter_pkg isaac_sim_bridge.launch.py \
  joint_names:='["shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint", "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"]'

# 指定控制模式（position, velocity, both）
ros2 launch isaac_sim_adapter_pkg isaac_sim_bridge.launch.py \
  control_mode:=velocity \
  publish_rate:=100.0
```

### 3. 测试桥接

在另一个终端：

```bash
# 查看 Isaac Sim 发布的关节状态
ros2 topic echo /joint_states

# 手动发送关节命令（测试）
ros2 topic pub /joint_states sensor_msgs/msg/JointState "
{
  header: {stamp: {sec: 0, nanosec: 0}, frame_id: ''},
  name: ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint', 'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint'],
  position: [0.0, -1.57, 1.57, -1.57, 1.57, 0.0],
  velocity: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
  effort: []
}"
```

## 📡 话题说明

### 输入话题

| 话题 | 类型 | 说明 |
|------|------|------|
| `/joint_trajectory_controller/joint_trajectory` | `trajectory_msgs/JointTrajectory` | 来自 moveit_servo/ros2_control 的轨迹命令（方案 B） |
| `/joint_states` | `sensor_msgs/JointState` | 来自 ros2_control 的关节命令（方案 A） |
| `/joint_states` (Isaac Sim) | `sensor_msgs/JointState` | 来自 Isaac Sim 的关节状态（我们订阅） |

### 输出话题

| 话题 | 类型 | 说明 |
|------|------|------|
| `/joint_command` | `sensor_msgs/JointState` | 发送到 Isaac Sim 的关节命令（我们发布） |
| `/joint_states` | `sensor_msgs/JointState` | 转发给其他节点的关节状态（我们发布） |

## ⚙️ 参数

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `joint_names` | string[] | `[]` | 关节名称列表（如果为空，将从 `/joint_states` 自动检测） |
| `control_mode` | string | `velocity` | 控制模式：`position`, `velocity`, 或 `both` |
| `publish_rate` | double | `100.0` | 命令发布频率（Hz） |

## 🔧 工作原理

```
┌─────────────────┐
│  ros2_control   │
│  (控制器)      │
└────────┬────────┘
         │ 发布 /joint_states (命令)
         ▼
┌─────────────────┐
│  Bridge Node    │
│  (本节点)       │
└────────┬────────┘
         │ 发布 /joint_command
         ▼
┌─────────────────┐
│   Isaac Sim     │
└────────┬────────┘
         │ 发布 /joint_states (状态)
         ▼
┌─────────────────┐
│  Bridge Node    │
│  (本节点)       │
└────────┬────────┘
         │ 发布 /joint_states (状态)
         ▼
┌─────────────────┐
│  ros2_control   │
│  (硬件接口)     │
└─────────────────┘
```

## ⚠️ 注意事项

1. **话题名称冲突**：
   - 桥接节点订阅和发布都使用 `/joint_states`
   - 这可能导致循环，需要确保：
     - ros2_control 硬件接口订阅的是桥接节点发布的 `/joint_states`
     - 控制器发布的命令通过其他话题（如 `/joint_trajectory_controller/joint_trajectory`）

2. **控制模式**：
   - `position`：只发送位置命令
   - `velocity`：只发送速度命令
   - `both`：同时发送位置和速度

3. **关节名称**：
   - 如果未指定，节点会从 Isaac Sim 的 `/joint_states` 自动检测
   - 确保 Isaac Sim 中的关节名称与 ROS2 配置一致

## 🚧 待实现功能

- [x] moveit_servo 到 Isaac Sim 桥接节点（方案 B）
- [ ] TF 发布节点（从关节状态计算 TF 树）
- [x] moveit_servo 集成 launch 文件
- [ ] 完整的端到端测试

## 📚 相关文档

- [技术路线文档](../../docs/isaac_sim_integration_roadmap.md)
- [Isaac Sim ROS2 桥接文档](https://docs.omniverse.nvidia.com/app_isaacsim/app_isaacsim/tutorial_ros2_bridge.html)
