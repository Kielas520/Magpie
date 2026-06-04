# UR5 RTDE 实时控制指南

## 概述

UR5 机械臂通过 **RTDE (Real-Time Data Exchange)** 直连控制，绕过 ros2_control，实现 500Hz 实时笛卡尔运动控制。

## 架构对比

### 旧方案（ros2_control）

```
action_executor → /execute_pose (Action)
  → ur5_ik_adapter (数值 IK ~10ms)
  → /scaled_joint_trajectory_controller (Action 协议)
  → ros2_control controller_manager
  → hardware_interface
  → UR5
```

**问题：**
- 主机端做数值 IK，误差累积
- JointTrajectory 单点无速度/加速度 profile
- ros2_control Action 协议延迟高
- 取消/重规划需要等待 Action 完成

### 新方案（RTDE）

```
action_executor → /execute_pose (Action, 不变)
  → ur_rtde_controller_node (PoseStamped → moveL)
  → TCP:30004 (RTDE 500Hz)
  → UR5 控制器内置轨迹规划 + IK
```

**优势：**
- IK 由 UR5 控制器内置解析解，精度和速度优于主机数值法
- `moveL` 自带梯形速度/加速度 profile，运动流畅
- 指令延迟从 >100ms 降至 <10ms
- 取消即时（`stopL`），无 Action 协议开销
- 上游节点（action_executor, VLM, tracking 等）**零改动**

## 控制链路

```
┌─────────────────────────────────────────────────────────────────┐
│  ROS2 侧                                                         │
│                                                                  │
│  VLM → Tracking → Object Pose → Kalman → Action Executor        │
│                                                  │               │
│                                    /execute_pose Action          │
│                                                  │               │
│                              ur_rtde_controller_node             │
│                               ├─ /joint_states (RTDE 读取)       │
│                               └─ moveL / stopL (RTDE 写入)       │
│                                                  │               │
│  robot_state_publisher ← /joint_states ←────────┘               │
│       │                                                          │
│       └─→ TF: base_link → ... → tool0 → right_arm_flange_link   │
│                                                                  │
├──────────────────────────────────────────────────────┼───────────┤
│  RTDE (绕开 ros2_control)                             │           │
│                                                       │           │
│                              TCP:30004 ────────────────────       │
│                                  │                               │
│                            UR5 控制器                            │
│                            - 内置 IK (解析解)                    │
│                            - 轨迹规划 (梯形 profile)             │
│                            - 实时执行 (500Hz)                    │
└─────────────────────────────────────────────────────────────────┘

ExternalControl URCap 在 UR5 上运行 (port 50002)，但 ur_robot_driver
不向其发送指令，仅做空闲监听。实际控制指令全部走 RTDE TCP:30004。
```

## 文件结构

```
src/ur_rtde_control_pkg/
├── package.xml
├── setup.py
├── setup.cfg
└── ur_rtde_control_pkg/
    ├── __init__.py
    └── ur_rtde_controller_node.py    ← 核心控制器
```

## UR5 示教器配置

**使用 External Control URCap，不需要切换模式。**

| 项目 | 旧方案 (ros2_control) | 新方案 (RTDE) |
|------|----------------------|--------------|
| External Control URCap | 需要 | **同样需要** |
| ExternalControl 端口 | 50001 → 改为 50002 | **50002（不变）** |
| 控制柜 IP | `192.168.10.174` | `192.168.10.174`（不变） |
| 控制协议 | ExternalControl 50002 传递轨迹 | RTDE TCP:30004 直发 moveL |
| ros2_control | scaled_joint_trajectory_controller | **完全不用** |

**示教器操作：**
1. 运行 External Control URCap 程序（和之前一样）
2. Custom port 保持 50002
3. 机器人进入 ExternalControl 等待连接状态即可

## 启动步骤

### 前置条件

```bash
# 确认 UR5 网络可达
ping -c 3 192.168.10.174

# 确认 ur_rtde 已安装
python3 -c "import rtde_control; print('OK')"
```

### 键盘测试

```bash
# 终端: 启动键盘控制 (不依赖视觉/VLM)
ros2 launch bringup ur5_keyboard_control.launch.py robot_ip:=192.168.10.174

# 按提示操作键盘: w/s 前后, a/d 左右, q/e 上下, r/f 旋转
# 按 ESC 退出, 按 Space 急停
```

### 全流程

```bash
# 默认速度 0.25 m/s, 加速度 1.2 m/s^2
ros2 launch bringup full_pipeline_ur5.launch.py robot_ip:=192.168.10.174

# 调整速度
ros2 launch bringup full_pipeline_ur5.launch.py robot_ip:=192.168.10.174 \
  rtde_speed:=0.5 rtde_accel:=2.0 rtde_timeout:=60.0
```

## 参数说明

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `robot_ip` | `192.168.10.174` | UR5 控制柜 IP |
| `speed` | `0.25` | moveL 线速度 (m/s)，范围 0.01 - 1.0 |
| `acceleration` | `1.2` | moveL 加速度 (m/s^2)，范围 0.1 - 5.0 |
| `timeout_sec` | `30.0` | 单次 moveTo 超时 (s) |
| `frame_id` | `base_link` | 目标位姿参考坐标系 |
| `reconnect_attempts` | `5` | RTDE 断连重试次数 |
| `reconnect_delay_sec` | `3.0` | 重试间隔 (s) |

## ROS2 接口

### 服务端 (Action Server)

| 名称 | 类型 | 说明 |
|------|------|------|
| `/execute_pose` | `magpie_interfaces/ExecutePose` | 控制机械臂移动到目标位姿 |

与旧方案接口完全一致，上游无需修改。

### 发布的 Topic

| 名称 | 类型 | 频率 | 说明 |
|------|------|------|------|
| `/ur_rtde_controller/joint_states` | `sensor_msgs/JointState` | 20Hz | RTDE 读取的关节状态 |
| `/ur_rtde_controller/tcp_pose` | `geometry_msgs/PoseStamped` | 20Hz | RTDE 读取的 TCP 位姿 |

> `ur_robot_driver` (headless) 同时发布 `/joint_states` 和 TF，两者互为冗余。

## Action 交互流程

```
Client (action_executor)
  │
  ├─ Send Goal (PoseStamped in base_link)
  │     │
  │     ▼
  │  ur_rtde_controller:
  │    ├─ 四元数 → 轴角 转换
  │    ├─ RTDEControlInterface.moveL(target, speed, accel, async=True)
  │    ├─ 循环:
  │    │   ├─ 检查取消请求 → stopL()
  │    │   ├─ 检查 isSteady()  (连续5次真 → 到位)
  │    │   ├─ 发布 Feedback (当前位姿, 进度)
  │    │   └─ 超时 → stopL() + abort
  │    └─ 到位 → succeed
  │
  ├─ Feedback (current_pose, progress, time_remaining)
  │
  └─ Result (success + error_message)
```

## 诊断命令

```bash
# 查看 RTDE 控制器日志
ros2 topic echo /rosout | grep ur_rtde_controller

# 查看当前 TCP 位姿 (RTDE)
ros2 topic echo /ur_rtde_controller/tcp_pose

# 查看当前 TCP 位姿 (TF)
ros2 run tf2_ros tf2_echo base_link tool0

# 手动测试 /execute_pose Action
ros2 action send_goal /execute_pose magpie_interfaces/action/ExecutePose \
  "{target_pose: {header: {frame_id: 'base_link'}, pose: {position: {x: 0.5, y: 0.1, z: 0.4}, orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}}}"

# 查看节点状态
ros2 node info /ur_rtde_controller_node

# 查看 Action 状态
ros2 action list
```

## 安全

### 急停

```bash
# 键盘控制模式: 按 Space 键
# 或直接按 UR5 示教器急停按钮
```

### 防护停止

RTDE 控制器每隔 5ms 检测连接状态，若 RTDE 断连：
1. 自动尝试重连 (最多 5 次, 间隔 3s)
2. Action 返回失败 (error_message: "RTDE connection lost during motion")

### 姿势范围

`moveL` 的目标位姿必须在 UR5 工作空间内 (85cm 半径半圆球)。若位姿不可达，UR5 控制器会拒绝并返回错误。

## 故障排查

| 症状 | 排查 |
|------|------|
| `RTDE not connected` | 检查网络: `ping 192.168.10.174`；确认机器人已开机且处于 Remote 模式 |
| `moveL failed` | 检查目标位姿是否在工作空间内；检查机器人是否处于 Protective Stop |
| 运动卡顿 | 降低速度: `rtde_speed:=0.1`；检查网络延迟: `ping -c 100 192.168.10.174` |
| Action 超时 | 增大 `rtde_timeout:=60.0`；检查目标位姿距离是否过远 |
| 导入错误 `rtde_control` | `pip install ur-rtde` |

## 依赖

```bash
# RTDE Python 库
pip install ur-rtde

# ROS2 系统包
# ros-humble-ur-description (URDF 用于 TF 树)
# ros-humble-robot-state-publisher (发布 TF)
# 不再需要 ros-humble-ur-robot-driver (除非需要 Dashboard)
```

---

## 技术细节

### moveL 控制模式

`moveL(pose, speed, acceleration, asynchronous=True)`:
- `pose`: `[x, y, z, rx, ry, rz]` — 轴角表示, 相对于基座
- `speed`: 末端线速度 (m/s)
- `acceleration`: 末端加速度 (m/s^2)
- `asynchronous=True`: 非阻塞, 命令发出后立即返回

UR5 控制器内部自动完成:
1. 解析逆运动学 (解析解, ~1ms)
2. 梯形速度/加速度轨迹规划
3. 关节伺服控制 (500Hz)

### 到位检测

控制器轮询 `RTDEControlInterface.isSteady()`:
- 连续 5 次返回 True (约 250ms) → 判定到位
- 配合 `getActualTCPPose()` 计算剩余距离用于进度反馈

### 取消处理

Action 取消时调用 `RTDEControlInterface.stopL(acceleration)`:
- 机械臂立即减速停止 (使用指定的加速度)
- 不会产生抖动或过冲
- 可立即发送新的 moveL 目标 (无缝衔接跟踪场景)
