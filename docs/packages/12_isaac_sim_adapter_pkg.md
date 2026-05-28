# isaac_sim_adapter_pkg — Isaac Sim 仿真桥接

## 概述

`isaac_sim_adapter_pkg` 是 **NVIDIA Isaac Sim** 与 ROS 2 之间的桥接包，负责将 ROS 2 的关节命令和轨迹转发到 Isaac Sim 仿真环境，实现仿真机械臂的实时双向控制。

## 基础信息

| 项目 | 说明 |
|------|------|
| 构建类型 | `ament_python` |
| ROS 依赖 | `rclpy`, `sensor_msgs`, `trajectory_msgs`, `geometry_msgs`, `tf2_ros`, `control_msgs` |
| 启动入口 | `isaac_sim_bridge_node` / `moveit_servo_to_isaac_bridge` |

## 两个桥接节点

| 节点 | 说明 | 输入 | 输出 |
|------|------|------|------|
| `isaac_sim_bridge_node` | 基础桥接（JointState 双向转发） | `/joint_states` | `/joint_command` |
| `moveit_servo_to_isaac_bridge` | MoveIt Servo 专用桥接 | JointTrajectory | `/joint_command` |

## Isaac Sim 接口

Isaac Sim 暴露两个标准 ROS 2 话题：

| 话题 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `/joint_command` | Isaac Sim 订阅 | `JointState` | 本节点发布到此话题控制机械臂 |
| `/joint_states` | Isaac Sim 发布 | `JointState` | 本节点订阅此话题获取状态 |

## 基础桥接节点 (`IsaacSimBridgeNode`)

### 数据流

```
ros2_control (控制器)
    │ 发布 /joint_states (命令)
    ▼
IsaacSimBridgeNode
    │ 发布 /joint_command
    ▼
Isaac Sim
    │ 发布 /joint_states (状态)
    ▼
IsaacSimBridgeNode
    │ 发布 /joint_states (状态)
    ▼
ros2_control (硬件接口反馈)
```

### 参数

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `joint_names` | `[]` | 关节名称列表（空=自动检测） |
| `control_mode` | `velocity` | 控制模式：position / velocity / both |
| `publish_rate` | 100.0 Hz | 命令发布频率 |

## MoveIt Servo 桥接节点 (`MoveItServoToIsaacBridge`)

### 数据流

```
moveit_servo → ros2_control → JointTrajectory → 本节点 → /joint_command → Isaac Sim
```

### 额外参数

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `controller_command_topic` | `/joint_trajectory_controller/joint_trajectory` | 控制器轨迹话题 |
| `use_trajectory_interpolation` | true | 是否对轨迹点进行线性插值 |

### 轨迹插值逻辑

```
收到 JointTrajectory (多个 waypoint)：
  1. 存储所有轨迹点
  2. 定时器回调中计算当前时间在轨迹中的位置
  3. 在两个最近路点之间线性插值
  4. 发布插值后的 JointState 到 /joint_command
```

## Launch 文件

### 基础桥接
```bash
ros2 launch isaac_sim_adapter_pkg isaac_sim_bridge.launch.py
```

### MoveIt Servo 桥接
```bash
ros2 launch isaac_sim_adapter_pkg moveit_servo_isaac.launch.py \
  controller_command_topic:=/joint_trajectory_controller/joint_trajectory \
  control_mode:=position \
  publish_rate:=100.0
```

## Isaac Sim 话题名称

| Isaac Sim 话题 | 方向 | ROS 2 话题 | 方向 |
|----------------|------|------------|------|
| `/joint_command` | 输入 | 本节点发布 | 输出 |
| `/joint_states` | 输出 | 本节点订阅 | 输入 |

## 注意事项

1. **话题名称冲突**：桥接节点同时订阅和发布 `/joint_states`，需确保 ros2_control 硬件接口订阅的是桥接节点发布的状态
2. **控制模式**：position 只发位置，velocity 只发速度，both 同时发
3. **关节名称**：未指定时从 Isaac Sim 的 `/joint_states` 自动检测，需确保名称与 ROS 2 配置一致
