# Ruckig 控制 Isaac Sim 机械臂技术路线

## 📋 概述

本文档说明如何将现有的 `ruckig_pkg`（笛卡尔空间轨迹规划）与 Isaac Sim 仿真环境集成，实现通过 Ruckig 控制 Isaac Sim 中的机械臂运动。

## 🔍 关键发现：参考 ur5_isaac_simulation

通过分析 `ur5_isaac_simulation` 包的实现，我们发现了一个**更简单的架构**：

### ur5_isaac_simulation 的架构

```
┌─────────────────┐
│  Action Client  │  (发送 FollowJointTrajectory)
└────────┬────────┘
         │
         ▼
┌─────────────────┐
│  Action Server  │  (ur5/follow_joint_trajectory)
│  ur5_controller │
└────────┬────────┘
         │ 轨迹插值 (cubic/quintic/LSPB)
         │ 采样轨迹点
         ▼
┌─────────────────┐
│  /joint_command │  (发布 JointState)
└────────┬────────┘
         │
         ▼
┌─────────────────┐
│   Isaac Sim     │
└────────┬────────┘
         │
         ▼
┌─────────────────┐
│  /joint_states  │  (订阅 JointState)
└─────────────────┘
```

**关键点**：
- ✅ **不需要 ros2_control**！直接使用 Action Server
- ✅ **不需要 moveit_servo**！直接接收 `FollowJointTrajectory` Action
- ✅ **直接发布到 `/joint_command`**：使用 `sensor_msgs/JointState`
- ✅ **订阅 `/joint_states`**：获取当前关节状态

## 🎯 推荐架构（简化版）

基于 `ur5_isaac_simulation` 的启发，我们有两个方案：

### 方案 A：直接转换 ruckig_pkg 输出（最简单）

```
┌─────────────────┐
│   ruckig_pkg    │  (笛卡尔空间轨迹规划)
│  (保持不变)     │
└────────┬────────┘
         │ 发布 TwistStamped 到 /servo_node/delta_twist_cmds
         ▼
┌─────────────────┐
│  Twist to Joint │  (新增：笛卡尔速度 → 关节速度)
│  Converter Node │
└────────┬────────┘
         │ 使用逆运动学 (IK)
         │ 发布 JointState 到 /joint_command
         ▼
┌─────────────────┐
│   Isaac Sim     │
└────────┬────────┘
         │
         ▼
┌─────────────────┐
│  /joint_states  │  (订阅，用于反馈)
└─────────────────┘
```

**优点**：
- 架构最简单
- 不需要 MoveIt 或 ros2_control
- 直接控制，延迟最低

**缺点**：
- 需要自己实现逆运动学（IK）
- 没有碰撞检测

### 方案 B：保留 moveit_servo（推荐，功能完整）

```
┌─────────────────┐
│   ruckig_pkg    │  (笛卡尔空间轨迹规划)
│  (保持不变)     │
└────────┬────────┘
         │ 发布 TwistStamped 到 /servo_node/delta_twist_cmds
         ▼
┌─────────────────┐
│  moveit_servo   │  (笛卡尔速度 → 关节速度)
│  (需要启动)     │
└────────┬────────┘
         │ 发布到控制器话题
         ▼
┌─────────────────┐
│  Servo to Isaac │  (新增：转换节点)
│  Bridge Node    │
└────────┬────────┘
         │ 订阅 moveit_servo 输出
         │ 发布 JointState 到 /joint_command
         ▼
┌─────────────────┐
│   Isaac Sim     │
└────────┬────────┘
         │
         ▼
┌─────────────────┐
│  /joint_states  │  (订阅，转发给 moveit_servo)
└─────────────────┘
```

**优点**：
- 利用 MoveIt 的逆运动学和碰撞检测
- 与现有 Gazebo 环境保持一致
- 功能完整

**缺点**：
- 需要配置 moveit_servo
- 架构稍复杂

## 🛠️ 实现方案 B（推荐）

### 步骤 1：创建 moveit_servo 到 Isaac Sim 的桥接节点

**文件位置**：`src/isaac_sim_adapter_pkg/isaac_sim_adapter_pkg/moveit_servo_to_isaac_bridge.py`

**功能**：
- 订阅 moveit_servo 的输出话题（通常是 `/servo_node/joint_trajectory` 或类似）
- 将轨迹转换为 `JointState` 消息
- 发布到 `/joint_command`
- 订阅 `/joint_states` 并转发给 moveit_servo（如果需要反馈）

**关键代码结构**：
```python
class MoveItServoToIsaacBridge(Node):
    def __init__(self):
        # 订阅 moveit_servo 输出
        self.servo_sub = self.create_subscription(
            JointTrajectory,  # 或 JointState
            '/servo_node/joint_trajectory',
            self.servo_callback,
            10
        )
        
        # 发布到 Isaac Sim
        self.isaac_pub = self.create_publisher(
            JointState,
            '/joint_command',
            10
        )
        
        # 订阅 Isaac Sim 状态
        self.isaac_sub = self.create_subscription(
            JointState,
            '/joint_states',
            self.isaac_state_callback,
            10
        )
```

### 步骤 2：配置 moveit_servo

需要确认 moveit_servo 的输出话题名称。通常可能是：
- `/servo_node/joint_trajectory` (trajectory_msgs/JointTrajectory)
- `/servo_node/joint_command` (sensor_msgs/JointState)
- 或其他配置的话题

### 步骤 3：创建 Launch 文件

**文件位置**：`src/isaac_sim_adapter_pkg/launch/moveit_servo_isaac.launch.py`

**功能**：
- 启动 moveit_servo
- 启动桥接节点
- 配置参数

## 🛠️ 实现方案 A（简化版，如果不需要 MoveIt）

### 步骤 1：创建笛卡尔速度到关节速度转换节点

**文件位置**：`src/isaac_sim_adapter_pkg/isaac_sim_adapter_pkg/cartesian_to_joint_velocity_node.py`

**功能**：
- 订阅 `/servo_node/delta_twist_cmds` (TwistStamped)
- 订阅 `/joint_states` (获取当前关节状态)
- 使用逆运动学（IK）将笛卡尔速度转换为关节速度
- 发布 `JointState` 到 `/joint_command`

**关键算法**：
```python
# 使用雅可比矩阵的伪逆
J = compute_jacobian(current_joint_positions)
joint_velocities = J^+ * cartesian_velocity
```

### 步骤 2：创建 Launch 文件

**文件位置**：`src/isaac_sim_adapter_pkg/launch/ruckig_isaac_direct.launch.py`

## 📝 Isaac Sim 接口（已确认）

### 话题

| 话题 | 类型 | 方向 | 说明 |
|------|------|------|------|
| `/joint_command` | `sensor_msgs/JointState` | 发布 | 发送关节命令（position, velocity, effort） |
| `/joint_states` | `sensor_msgs/JointState` | 订阅 | 接收关节状态（position, velocity, effort） |

### 消息格式

**`/joint_command`**：
```python
JointState(
    header=Header(stamp=..., frame_id=''),
    name=['shoulder_pan_joint', 'shoulder_lift_joint', ...],
    position=[0.0, -1.57, 1.57, ...],  # 可选
    velocity=[0.0, 0.0, 0.0, ...],     # 可选
    effort=[]                           # 可选
)
```

**`/joint_states`**：
```python
JointState(
    header=Header(stamp=..., frame_id=''),
    name=['shoulder_pan_joint', 'shoulder_lift_joint', ...],
    position=[0.0, -1.57, 1.57, ...],
    velocity=[0.0, 0.0, 0.0, ...],
    effort=[0.0, 0.0, 0.0, ...]
)
```

## 🚀 推荐实现顺序

### 阶段 1：基础桥接（必须）

1. ✅ 创建 `IsaacSimBridgeNode`（已完成）
   - 处理 `/joint_states` 和 `/joint_command` 的双向转换
   - 支持自动检测关节名称

2. ⚠️ 创建 `MoveItServoToIsaacBridge` 或 `CartesianToJointVelocityNode`
   - 根据选择的方案实现

3. ⚠️ 创建 TF 发布节点
   - 从 `/joint_states` 计算正向运动学
   - 发布 `base_link` → `tool0` 的 TF

### 阶段 2：集成测试（必须）

4. ⚠️ 测试 ruckig_pkg → moveit_servo → Isaac Sim 链路
5. ⚠️ 调整控制频率和参数
6. ⚠️ 验证轨迹执行精度

### 阶段 3：优化（可选）

7. ⚠️ 添加错误处理和重连机制
8. ⚠️ 性能优化（降低延迟）
9. ⚠️ 添加可视化（RViz）

## 📚 参考实现

### ur5_isaac_simulation 的关键代码

**发布命令到 Isaac Sim**：
```python
# ur5_controller.py 第 49-51 行
self.robot_isaac_pub = self.create_publisher(
    JointState,
    "/joint_command",
    10
)

# 第 497-498 行：执行轨迹时发布
self.robot_isaac_pub.publish(self.actual_trajectory_to_send)
```

**订阅状态从 Isaac Sim**：
```python
# ur5_controller.py 第 55-59 行
self.create_subscription(
    JointState,
    '/joint_states',
    self.update_joint_state,
    10
)
```

**轨迹插值**：
- 实现了 cubic, quintic, LSPB, minimum time 等多种插值方法
- 在 `execute_trajectory` 中持续采样并发布

## ⚠️ 注意事项

1. **控制频率**：
   - ruckig_pkg: 100Hz (control_cycle: 0.01)
   - moveit_servo: 通常 50-100Hz
   - Isaac Sim: 取决于仿真步长（通常 60-120Hz）
   - **建议**：统一使用 100Hz

2. **关节名称**：
   - 确保 Isaac Sim 中的关节名称与 ROS2 配置一致
   - UR5 标准关节名称：
     - `shoulder_pan_joint`
     - `shoulder_lift_joint`
     - `elbow_joint`
     - `wrist_1_joint`
     - `wrist_2_joint`
     - `wrist_3_joint`

3. **坐标系**：
   - `base_frame`: `base_link`
   - `ee_frame`: `tool0`
   - 确保 Isaac Sim 中的坐标系名称与 ROS2 一致

4. **消息格式**：
   - Isaac Sim 使用标准的 `sensor_msgs/JointState`
   - 可以只发送 `position`，或只发送 `velocity`，或两者都发送
   - 根据控制模式选择

## 🎯 下一步行动

1. **选择方案**：
   - 方案 A：简单直接，但需要实现 IK
   - 方案 B：功能完整，但需要配置 MoveIt

2. **实现桥接节点**：
   - 根据选择的方案创建相应的转换节点

3. **测试**：
   - 先测试基础桥接（已实现）
   - 再测试完整链路

## 📚 相关资源

- [ur5_isaac_simulation 源码](../../src/ur5_isaac_simulation/)
- [Isaac Sim ROS2 桥接文档](https://docs.omniverse.nvidia.com/app_isaacsim/app_isaacsim/tutorial_ros2_bridge.html)
- [moveit_servo 文档](https://moveit.picknik.io/humble/doc/examples/realtime_servo/realtime_servo_tutorial.html)
