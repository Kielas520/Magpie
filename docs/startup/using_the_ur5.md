# UR5 RTDE 实时控制指南

## 概述

UR5 通过 **RTDE (Real-Time Data Exchange)** 直连控制，绕过 ros2_control，实现 500Hz 笛卡尔运动控制。

```
global_planner → /arm_cmd (Topic, ArmCmd) → ur_rtde_controller_node
  → servoL/moveL(target, speed, accel) → TCP:30004 → UR5 内置 IK + 轨迹规划
```

**优势：** IK 由 UR5 控制器内置解析解，精度优于主机数值法；Topic 驱动无 Action 协议开销；servoL 支持 50Hz 实时位姿流。

## 示教器配置

1. 安装并运行 External Control URCap 程序
2. Custom port 设为 **50002**
3. 机器人进入 ExternalControl 等待连接状态

| 项目 | 值 |
|------|-----|
| External Control URCap | 需要 |
| ExternalControl 端口 | 50002 |
| 控制柜 IP | `192.168.10.174` |
| RTDE 控制端口 | TCP:30004 (直发 moveL) |
| ros2_control | 不需要 |

## 启动步骤

### 前置检查

```bash
ping -c 3 192.168.10.174
python3 -c "import rtde_control; print('OK')"
```

### 全流程启动

```bash
# 默认速度 0.50 m/s, 加速度 1.2 m/s²
ros2 launch magpie_bringup full_pipeline_ur5.launch.py robot_ip:=192.168.10.174

# 调整速度/加速度/超时
ros2 launch magpie_bringup full_pipeline_ur5.launch.py robot_ip:=192.168.10.174 \
  speed:=0.5 acceleration:=2.0 timeout_sec:=60.0
```

## 参数说明

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `robot_ip` | `192.168.10.174` | UR5 控制柜 IP |
| `speed` | `0.50` | moveL/servoL 线速度 (m/s)，范围 0.01-1.0 |
| `acceleration` | `1.2` | moveL/servoL 加速度 (m/s²)，范围 0.1-5.0 |
| `timeout_sec` | `30.0` | 单次 moveTo 超时 (s) |
| `gripper_port` | `/dev/ttyUSB0` | 夹爪串口 |

## ROS 2 接口

### 订阅的 Topic

| 名称 | 类型 | 说明 |
|------|------|------|
| `/arm_cmd` | `magpie_interfaces/ArmCmd` | 末端位姿控制：mode=`goto`→moveL，mode=`track`→servoL，mode=`stop`→急停 |

### 发布的 Topic

| 名称 | 类型 | 频率 | 说明 |
|------|------|------|------|
| `/ur_rtde_controller/joint_states` | `sensor_msgs/JointState` | 20Hz | 关节状态 (RTDE 读取) |
| `/ur_rtde_controller/tcp_pose` | `geometry_msgs/PoseStamped` | 20Hz | TCP 位姿 |

## 交互流程

```
global_planner (或 /arm_cmd 发布者)
  │
  ├─ goto:  /arm_cmd + mode=goto
  │     │
  │     ▼
  │  ur_rtde_controller_node:
  │    ├─ 四元数 → 轴角转换
  │    ├─ RTDEControlInterface.moveL(target, speed, accel, async=True)
  │    ├─ 循环:
  │    │   ├─ 发布 Feedback via /executor/state
  │    │   ├─ 检查 isSteady() (连续5次 → 到位)
  │    │   └─ 超时 → stopL() + abort
  │    └─ 到位 → succeed (更新状态)
  │
  ├─ track: /arm_cmd + mode=track (50Hz 流)
  │     │
  │     ▼
  │  ur_rtde_controller_node:
  │    ├─ 独立伺服线程 (Ruckig 插值平滑)
  │    ├─ RTDEControlInterface.servoL(target, lookahead, gain)
  │    └─ 连续位姿流，无阻塞
  │
  ├─ stop: /arm_cmd + mode=stop
  │     │
  │     ▼
  │  ur_rtde_controller_node:
  │    ├─ 停止伺服线程
  │    ├─ RTDEControlInterface.servoStop(accel × 5.0)
  │    └─ 重置 Ruckig 初始化状态
```

到位检测 (goto): 轮询 `isSteady()` 连续 5 次 True (约 250ms) 判定到位。

## 诊断命令

```bash
# 查看 RTDE 控制器日志
ros2 topic echo /rosout | grep ur_rtde_controller

# 查看 TCP 位姿 (RTDE)
ros2 topic echo /ur_rtde_controller/tcp_pose

# 查看 TCP 位姿 (TF)
ros2 run tf2_ros tf2_echo base_link right_arm_flange_link

# 手动测试 goto (/arm_cmd)
ros2 topic pub --once /arm_cmd magpie_interfaces/msg/ArmCmd \
  "{target_pose: {header: {frame_id: 'base_link'}, pose: {position: {x: 0.5, y: 0.1, z: 0.4}, orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}}, mode: 'goto'}"

# 手动测试 servoL 跟踪
ros2 topic pub --rate 50 /arm_cmd magpie_interfaces/msg/ArmCmd \
  "{target_pose: {header: {frame_id: 'base_link'}, pose: {position: {x: 0.4, y: 0.1, z: 0.3}, orientation: {w: 1.0}}}, mode: 'track'}"

# 查看节点状态
ros2 node info /ur_rtde_controller_node
```

## 安全

- **急停**: UR5 示教器急停按钮 (物理)
- **防护停止**: RTDE 断连时自动重连 (最多 5 次, 间隔 3s)，Action 返回失败
- **工作空间**: moveL 目标位姿必须在 UR5 85cm 工作半径内，否则控制器拒绝

## 故障排查

| 症状 | 排查 |
|------|------|
| `RTDE not connected` | `ping 192.168.10.174`；确认机器人已开机且 Remote 模式 |
| `moveL failed` | 检查位姿是否在工作空间内；检查是否处于 Protective Stop |
| 运动卡顿 | 降低速度: `speed:=0.1`；检查网络延迟 |
| servoL 超时 | 增大 `timeout_sec:=60.0`；检查目标距离是否过远 |
| servoL 抖动 | gain 太高或 lookahead 太短: 降 `servol_gain` 到 200，升 lookahead 到 0.12 |
| `import rtde_control` 失败 | `pip install ur-rtde` |
| UR5 网络断连 | CycloneDDS 绑定 `lo` 接口 → 禁用 CycloneDDS 或手动指定网络接口 |

## 调试参数

UR RTDE 控制器支持以下调试开关（默认全部关闭）：

| 参数 | 默认 | 说明 |
|------|------|------|
| `debug_replan` | `false` | Ruckig 重规划日志 |
| `debug_timing` | `false` | 收包→IK→servoJ 每段耗时 |
| `debug_servo` | `false` | servoJ 关节指令日志 |
| `debug_stop` | `false` | stop 命令收发日志 |

## 技术细节

### moveL 控制

`moveL(pose, speed, acceleration, asynchronous=True)`:
- `pose`: `[x, y, z, rx, ry, rz]` (轴角), 相对于基座
- `speed`: 末端线速度 (m/s)
- 非阻塞模式，命令发出后立即返回

UR5 控制器内部自动完成: 解析 IK (解析解, ~1ms) → 梯形速度轨迹规划 → 关节伺服 (500Hz)

### 取消处理

Action 取消时调用 `stopL(acceleration)`，机械臂立即减速停止，不产生抖动，可立即发送新的 moveL 目标。

### 依赖

```bash
pip install ur-rtde

# ROS 2 系统包 (apt)
# ros-humble-ur-description  (URDF 用于 TF)
# ros-humble-robot-state-publisher

# 不再需要 ros-humble-ur-robot-driver
```
