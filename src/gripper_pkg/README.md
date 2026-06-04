# gripper_pkg

夹爪控制 — 通过 Modbus RTU 协议控制 ChangingTek 和 Robotiq 2F-140 两种夹爪。

## Overview

`gripper_pkg` 包含两组实现：ChangingTek 夹爪通过 `claw_agent.py` 使用 Modbus RTU FC6 读写寄存器控制位置/速度/力度；Robotiq 2F-140 夹爪通过 `robotiq_2f140_agent.py` 使用 Modbus RTU FC16 控制激活/位置/速度/力。使用 `threading.Lock()` 保护串口通信，支持自动重连和 udev 设备授权。

## Dependencies

- ROS: `rclpy`, `std_msgs`
- Python: `minimalmodbus`, `pyserial`

## Interfaces

| Topic | Type | Direction | Description |
|-------|------|-----------|-------------|
| `/gripper_cmd` | `Float64` | Sub (ChangingTek) | ≤0=闭合, ≥1=张开, 中间值=线性插值 |
| `/gripper` | `Bool` | Sub (Robotiq 2F-140) | True=夹取, False=释放 |
| `/gripper_status` | `String` | Pub (Robotiq 2F-140) | 状态信息 |

## Usage

```bash
# ChangingTek 夹爪
ros2 run gripper_pkg gripper_node \
  --ros-args -p serial_port:=/dev/ttyUSB0 -p baudrate:=115200

# Robotiq 2F-140 夹爪
ros2 run gripper_pkg robotiq_2f140_node \
  --ros-args -p serial_port:=/dev/ttyUSB0 -p grip_position:=200

# 测试
ros2 topic pub /gripper std_msgs/msg/Bool "{data: true}" --once  # 夹取
ros2 topic pub /gripper std_msgs/msg/Bool "{data: false}" --once  # 释放
```

## Key Parameters

### ChangingTek
| 参数 | 默认值 | 说明 |
|------|--------|------|
| `serial_port` | `/dev/ttyUSB0` | 串口设备路径 |
| `baudrate` | 115200 | 波特率 |
| `speed` | 80 | 夹爪速度 |
| `force` | 100 | 夹爪力度 |

### Robotiq 2F-140
| 参数 | 默认值 | 说明 |
|------|--------|------|
| `serial_port` | `/dev/ttyUSB0` | 串口设备路径 |
| `baudrate` | 115200 | 波特率 |
| `slave_address` | 9 | Modbus 从站地址 |
| `grip_position` | 200 | 目标位置 (0=开, 255=闭) |

## Hardware

USB 转 RS-485 设备 (CH340 芯片), 需配置 udev 权限:
```bash
echo 'SUBSYSTEM=="tty", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="7523", MODE="0666"' \
  | sudo tee /etc/udev/rules.d/99-ch340.rules
```

Robotiq 2F-140 需独立 24V DC 电源，不可仅靠 USB 供电。

## Key Files

```
gripper_pkg/
├── gripper_pkg/
│   ├── gripper_node.py                             # 主节点 (ChangingTek)
│   ├── claw_agent.py                               # ChangingTek Modbus 驱动
│   ├── robotiq_2f140_node.py                       # Robotiq 2F-140 节点
│   ├── robotiq_2f140_agent.py                      # Robotiq 2F-140 Modbus 驱动
│   └── dexterous_hand_float64_gripper_node.py      # 灵巧手桥接 (无串口逻辑)
```
