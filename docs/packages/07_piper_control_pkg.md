# piper_control_pkg — Piper 机械臂控制

## 概述

`piper_control_pkg` 通过 CAN 总线控制 **Piper 机械臂**（星动纪元 Q5 双臂机器人适配）。提供 `/execute_pose` ActionServer 和 `/gripper` 控制订阅，可无缝替换 ruckig_pkg 作为机械臂后端。

## 基础信息

| 项目 | 说明 |
|------|------|
| 构建类型 | `ament_python` |
| SDK | `piper_sdk` (C_PiperInterface_V2, CAN 通信) |
| ROS 依赖 | `rclpy`, `geometry_msgs`, `tf2_ros`, `magpie_interfaces` |
| 启动入口 | `ros2 run piper_control_pkg piper_control_node` / `ros2 run piper_control_pkg sim_piper_node` |

## 两个节点

| 节点 | 说明 | 硬件 |
|------|------|------|
| `piper_control_node` | 真机控制 | Piper SDK + CAN 总线 |
| `sim_piper_node` | 仿真验证 | 纯 Python IK 求解器 + RViz 可视化 |

## 真机节点：PiperControlNode

### UNIT 转换
```
ROS 单位 (m, rad) ↔ Piper SDK 单位 (0.001mm, millidegrees)
  m → SDK: × 1_000_000
  rad → SDK: × 180_000/π
```

### 接口

| 接口 | 类型 | 说明 |
|------|------|------|
| `/execute_pose` | ActionServer | 接收 PoseStamped 目标位姿 |
| `/gripper` | Subscriber (Bool) | True=闭合, False=张开 |
| `/go_home` | Service (Trigger) | 所有关节回零 |
| `piper/joint_states` | Publisher | 关节状态发布 |
| `piper/end_pose` | Publisher | 末端位姿发布 |
| TF | Broadcaster | base_link → right_arm_flange_link |

### 关键参数

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `can_port` | `can0` | CAN 总线接口 |
| `auto_enable` | True | 启动时自动使能 |
| `move_speed_rate` | 50 | 运动速度百分比 |
| `move_mode` | 0 | 0=MOVE_P, 1=MOVE_J, 2=MOVE_L |
| `pose_tolerance_xy` | 0.01 m | XY 位置容差 |
| `pose_tolerance_z` | 0.01 m | Z 位置容差 |
| `pose_timeout` | 10.0 s | 运动超时 |
| `gripper_open_pos` | 0.05 m | 夹爪张开位置 |
| `gripper_close_pos` | 0.01 m | 夹爪闭合位置 |

### 工作流程

```
1. 连接 CAN → 使能 6 个电机 + 夹爪
2. 自动回零 (go home)
3. 收到 /execute_pose Goal → 四元数转欧拉角
   → 单位转换 → EndPoseCtrl(x, y, z, rx, ry, rz)
4. 轮询 motion_status 等待运动完成
5. 定时发布关节状态 + 末端位姿 + TF
```

### 自动恢复特性

- 监控示教模式退出（ctrl_mode 从 0x02 切回）
- 自动恢复 CAN 控制模式和 move_mode
- 检测错误码并尝试清除

### 销毁流程

```
destroy_node() → go_home(3s超时) → disable arm → disconnect CAN
```

## 仿真节点：SimPiperNode

纯 Python 实现，无外部硬件依赖：

- **URDF 解析**：从 xacro 文件提取关节链（原点、轴、限位）
- **正运动学**：DH 参数法计算末端 4x4 矩阵
- **逆运动学**：阻尼最小二乘法（DLS）+ 数值雅可比
- **轨迹插值**：线性插值生成平滑关节轨迹
- **发布**：`/joint_states` 直接驱动 RViz 中的 robot_state_publisher

启动方式：
```bash
ros2 run piper_control_pkg sim_piper_node --ros-args -p urdf_path:=/path/to/piper_description.urdf
```
