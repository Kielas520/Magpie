# ur_rtde_control_pkg

UR5 RTDE 笛卡尔控制 — 通过 RTDE (TCP:30004, 500Hz) 直接控制 UR5 机械臂，替换 ros2_control 链路。

## Overview

订阅 `/arm_cmd` Topic (`magpie_interfaces/ArmCmd`) 接收末端位姿指令，按 mode 字段区分：
- `mode=goto` → `moveL()` 点到点运动
- `mode=track` → `servoL()` 实时位姿流 (50Hz)

内部使用 RTDE 笛卡尔运动让 UR5 控制器自行 IK + 轨迹规划。支持 `stopL` 即时停止、Ruckig 轨迹平滑、自动断连重试、持续发布 TF (`base_link → right_arm_flange_link`) 和 joint_states。

## Dependencies

- ROS: `rclpy`, `magpie_interfaces`, `sensor_msgs`, `geometry_msgs`, `tf2_ros`
- Python: `numpy`, `rtde_control`, `rtde_receive`, `ruckig`

## Interfaces

| Topic | Type | Direction | Description |
|-------|------|-----------|-------------|
| `/arm_cmd` | `ArmCmd` | Sub | 末端位姿控制 (mode=goto→moveL, mode=track→servoL) |
| `/ur_rtde_controller/joint_states` | `JointState` | Pub | 关节状态 (20Hz) |
| `/ur_rtde_controller/tcp_pose` | `PoseStamped` | Pub | TCP 实际位姿 |
| TF `base_link → right_arm_flange_link` | TF | Pub | 末端法兰 TF |

## Usage

```bash
ros2 run ur_rtde_control_pkg ur_rtde_controller_node \
  --ros-args -p robot_ip:=192.168.10.174 \
              -p speed:=0.5 \
              -p acceleration:=1.2
```

## Key Parameters

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `robot_ip` | `192.168.10.174` | UR5 控制柜 IP |
| `speed` | 0.25 m/s | moveL 线速度 |
| `acceleration` | 1.2 m/s² | moveL 加速度 |
| `timeout_sec` | 10.0 | 单次 moveTo 超时 |

## Key Files

```
ur_rtde_control_pkg/
├── ur_rtde_control_pkg/
│   └── ur_rtde_controller_node.py    # ROS 2 节点 (351 行)
├── package.xml
└── setup.py
```
