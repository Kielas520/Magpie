# UR5 控制方式详解

## 核心架构

全管线统一使用 `scaled_joint_trajectory_controller`（关节轨迹控制器），通过 `ur5_ik_adapter_node` 将 Cartesian 目标转换为关节轨迹。

```
action_executor → /execute_pose (Action, PoseStamped)
    → ur5_ik_adapter_node (numerical IK)
        → /scaled_joint_trajectory_controller/follow_joint_trajectory
            → UR5
```

**优势**：
- 无需 controller 切换，`scaled_joint_trajectory_controller` 启动即激活
- 无需 MoveIt Servo / Ruckig 等额外组件
- IK 精度 < 1µm, 计算耗时 < 1ms
- 支持 UR 示教器速度缩放 slider 实时调节

## 启动

```bash
# 全管线
ros2 launch bringup full_pipeline_ur5.launch.py robot_ip:=192.168.10.174

# 仅 UR 驱动
ros2 launch ur_robot_driver ur_control.launch.py \
  ur_type:=ur5 robot_ip:=192.168.10.174 headless_mode:=true
```

`scaled_joint_trajectory_controller` 默认激活（参数 `initial_joint_controller:=scaled_joint_trajectory_controller`, `activate_joint_controller:=true`）。

## test_scaled_joint_trajectory_controller 工作原理

```
test_scaled_joint_trajectory_controller.launch.py
  → publisher_joint_trajectory_controller 节点
      → /scaled_joint_trajectory_controller/joint_trajectory (Topic)
          → scaled_joint_trajectory_controller (ros2_control)
              → UR5 执行
```

1. 从 YAML (`test_goal_publishers_config.yaml`) 读取 4 组预设关节角度
2. 每隔 6 秒发布一条 `JointTrajectory` 消息
3. 控制器解析消息，通过 FollowJointTrajectory Action 执行轨迹

**注意**：test 发送的是 topic 消息（单向），不等待执行结果。

## 手动发送关节轨迹

```bash
# 通过 Action（推荐，有反馈）
ros2 action send_goal /scaled_joint_trajectory_controller/follow_joint_trajectory \
  control_msgs/action/FollowJointTrajectory "{
    trajectory: {
      joint_names: ['shoulder_pan_joint','shoulder_lift_joint','elbow_joint',
                    'wrist_1_joint','wrist_2_joint','wrist_3_joint'],
      points: [{
        positions: [0.785, -1.57, 0.785, 0.785, 0.785, 0.785],
        time_from_start: {sec: 4, nanosec: 0}
      }]
    }
  }"

# 通过 Topic（单向）
ros2 topic pub /scaled_joint_trajectory_controller/joint_trajectory \
  trajectory_msgs/msg/JointTrajectory "{
    joint_names: ['shoulder_pan_joint','shoulder_lift_joint','elbow_joint',
                  'wrist_1_joint','wrist_2_joint','wrist_3_joint'],
    points: [{
      positions: [0.0, -1.57, 0.0, 0.0, 0.0, 0.0],
      time_from_start: {sec: 4, nanosec: 0}
    }]
  }"
```

## 发送 Cartesian 目标

```bash
ros2 action send_goal /execute_pose magpie_interfaces/action/ExecutePose "{
  target_pose: {
    header: {frame_id: 'base_link'},
    pose: {
      position: {x: 0.4, y: 0.0, z: 0.3},
      orientation: {x: 0.0, y: 0.707, z: 0.0, w: 0.707}
    }
  }
}"
```

## 控制器管理

```bash
# 查看控制器状态
ros2 control list_controllers

# 自动激活的控制器：
#   joint_state_broadcaster
#   io_and_status_controller
#   speed_scaling_state_broadcaster
#   force_torque_sensor_broadcaster
#   tcp_pose_broadcaster
#   ur_configuration_controller
#   friction_model_controller
#   scaled_joint_trajectory_controller  ← 关键
```

## 读取当前位姿

```bash
# TCP 位姿
ros2 run tf2_ros echo base_link tool0

# 关节角度
ros2 topic echo /joint_states
```

## 配置参数 (scaled_joint_trajectory_controller)

```yaml
scaled_joint_trajectory_controller:
  ros__parameters:
    joints: [shoulder_pan_joint, shoulder_lift_joint, elbow_joint,
             wrist_1_joint, wrist_2_joint, wrist_3_joint]
    command_interfaces: [position]
    state_interfaces: [position, velocity]
    state_publish_rate: 100.0
    action_monitor_rate: 20.0
    constraints:
      stopped_velocity_tolerance: 0.2
      shoulder_pan_joint: {trajectory: 0.2, goal: 0.1}
    speed_scaling_interface_name: speed_scaling/speed_scaling_factor
```

`speed_scaling_interface_name` 从 UR 示教器速度 slider 读取实时缩放系数。

## ur5_ik_adapter_node 参数

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `motion_duration_sec` | 3.0 | 轨迹执行时间 (s) |
| `timeout_sec` | 30.0 | Action 超时 (s) |
