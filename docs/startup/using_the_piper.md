# 机械臂实操指南

> 写给第一次接触真机的人。本文是实操清单，不是理论。

## 控制模式

Piper 机械臂的两种模式：

```
【示教模式】你用手推机械臂走，电机顺从外力         ctrl_mode = 0x02
【CAN 控制】程序通过 CAN 总线发指令，忽略外力       ctrl_mode = 0x01
```

本项目使用 CAN 控制模式。`piper_control_node` 启动时自动切到 0x01，中途被推入示教模式后会自动恢复。

## 三种运动模式

| 模式 | 值 | 含义 |
|------|-----|------|
| MOVE_P | 0 | 末端直线走到目标 (默认) |
| MOVE_J | 1 | 关节空间运动，各关节同步到达 |
| MOVE_L | 2 | 线性运动，末端严格走直线 |

默认 MOVE_P，归零时临时切 MOVE_J。

## 上电前检查

```
□ 机械臂周围无障碍物 (特别是归零路径)
□ CAN 线缆已连接 (USB-CAN ↔ 机械臂控制器)
□ 电源已接，急停按钮未按下
```

## 上电后检查

```
□ can0 存在: ip link show can0
□ 如不存在:
      sudo ip link set can0 type can bitrate 1000000
      sudo ip link set up can0
□ 夹爪空载 (归零时夹爪也会运动)
```

## 启动节点后确认

```
□ 日志: "[PiperControlNode] Arm enabled" → 使能成功
□ 日志: "Home motion completed" → 归零成功
□ 没有则排查: CAN 连接、急停状态、错误码
```

## 使能与归零

```
使能 (EnableArm)  → 电机通电，抱闸释放，但仍静止
归零 (Go Home)    → 所有关节运动到 0° 位置
```

使能是一次性激活，归零失败不需重新使能，直接重发 `JointCtrl(0,0,0,0,0,0)` 即可。

## 三级指令控制

### L3: 任务语义 (VLM 自动)

```bash
ros2 service call /vlm/task_command magpie_interfaces/srv/VlmCommand \
  "{command: '请找到画面中的红色杯子'}"
```

### L2: 末端位姿 (调试常用)

```bash
ros2 action send_goal /execute_pose magpie_interfaces/action/ExecutePose "
{
  target_pose: {
    header: {frame_id: 'base_link'},
    pose: {
      position: {x: 0.4, y: 0.0, z: 0.3},
      orientation: {x: 0.0, y: 0.707, z: 0.0, w: 0.707}
    }
  }
}"
```

### L1: 关节层 (底层紧急)

```python
self._piper.JointCtrl(0, 0, 0, 0, 0, 0)   # 归零
self._piper.MotionCtrl_1(emergency_stop=0, track_ctrl=3)  # 紧急停止
```

## 关键参数速查

### Piper 控制参数

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `can_port` | `can0` | CAN 接口名 |
| `auto_enable` | True | 启动时自动使能 |
| `move_mode` | 0 (MOVE_P) | 运动模式 |
| `move_speed_rate` | 50 | 速度百分比 (0-100) |
| `pose_timeout` | 10.0 s | 运动超时 |
| `gripper_close_pos` | 0.01 m | 夹爪闭合位置 |
| `gripper_open_pos` | 0.05 m | 夹爪张开位置 |
| `gripper_effort` | 1.0 N/m | 夹持力 |

### 动作执行参数

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `move_to_z_offset` | 0.22 m | 物体上方悬停高度 |
| `move_to_x_offset` | -0.05 m | 向自己方向偏移 |
| `move_to_lock_xy_thresh` | 0.08 m | 近场锁定距离 |
| `move_to_tracking_timeout_sec` | 20.0 s | moveTo 超时 |
| `grip_z_clamp` | 0.24 m | 电子围栏最低 Z |

## 常见故障

| 现象 | 排查 |
|------|------|
| "Failed to enable arm" | 急停释放、`ip link show can0`、断电 30s 重启 |
| "Home motion timeout" | 已在零位 (偏差 <0.1° 自动判定成功)；检查使能 |
| moveTo 不结束 | 检查 `/tracking/result` 话题、`/object_pose/target` 话题 |
| 夹爪不动作 | 检查 `/gripper` 话题发布者、夹爪是否卡住 |

## 安全铁律

1. 第一次运行降速: `move_speed_rate:=20`
2. 急停按钮手能够到，牢记位置
3. 归零前确认路径无障碍 (关节最短路径，非末端直线)
4. 掉电后抱闸锁死，手推不动 — 切勿强力推拉
5. 先仿真后真机: `sim_piper_node` + RViz 看轨迹
