# gripper_pkg — 夹爪控制

## 概述

`gripper_pkg` 通过 **Modbus RTU** 协议控制 **ChangingTek 夹爪**，接收 Float64 指令实现抓取、释放和位置控制。

## 基础信息

| 项目 | 说明 |
|------|------|
| 构建类型 | `ament_python` |
| Python 依赖 | `minimalmodbus`, `pyserial` |
| ROS 依赖 | `rclpy`, `std_msgs` |
| 通信方式 | Modbus RTU over USB (CH340 芯片) |
| 启动入口 | `ros2 run gripper_pkg gripper_node` |

## 文件结构

```
gripper_pkg/
├── gripper_pkg/
│   ├── gripper_node.py                             # 主节点
│   ├── claw_agent.py                               # ChangingTek Modbus 驱动
│   └── dexterous_hand_float64_gripper_node.py      # 灵巧手话题桥接（无串口逻辑）
└── doc/
    └── README.MD                                    # 使用文档（含 udev 配置）
```

## 主节点：GripperNode

### 订阅
| 话题 | 类型 | 说明 |
|------|------|------|
| `/gripper_cmd` | `Float64` | ≤0=闭合, ≥1=张开, 中间值=线性插值 |

### 参数

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `serial_port` | `/dev/ttyUSB0` | 串口设备路径 |
| `baudrate` | 115200 | 波特率 |
| `speed` | 80 | 夹爪速度 |
| `force` | 100 | 夹爪力度 |
| `retry_interval` | 2.0 s | 串口连接重试间隔 |

### 自动重连机制

- 启动时尝试连接 `/dev/ttyUSB0`
- 如果串口设备不存在，启动定时器每 2 秒重试
- 设备出现后自动初始化 `ChangingTekClawAgent`

## ChangingTekClawAgent (`claw_agent.py`)

### Modbus 寄存器

| 地址 | 功能 | 说明 |
|------|------|------|
| `0x0102` | 位置高 8 位 | 夹爪目标位置（高字） |
| `0x0103` | 位置低 8 位 | 夹爪目标位置（低字） |
| `0x0104` | 速度 | 运动速度 |
| `0x0105` | 力度 | 夹持力 |
| `0x0108` | 运动触发 | 写 1 触发运动 |

### 默认值

| 属性 | 值 | 说明 |
|------|-----|------|
| `device_id` | 1 | Modbus 设备地址 |
| `global_speed` | 80 | 全局速度 |
| `global_force` | 100 | 全局力度 |
| `grip_position` | 10000 | 闭合位置 |
| `release_position` | 0 | 张开位置 |

### 线程安全

所有 Modbus 写操作使用 `threading.Lock()` 保护，防止多线程并发通信导致数据错乱。

### 控制流程

```
grip(position, speed, force):
  1. write_position(position)
  2. write_speed(speed)
  3. write_force(force)
  4. trigger_motion()  ← 写 0x0108=1
```

## 灵巧手桥接节点 (`dexterous_hand_float64_gripper_node.py`)

- **无串口逻辑** — 纯话题层转发
- 订阅 `gripper` (Float64)，仅转发 `0.0`（抓取）和 `1.0`（张开）到 `gripper_cmd`
- 中间值被忽略并发出 warning

## 硬件前置条件

1. USB 串口设备：QinHeng Electronics CH340
2. 设备节点：`/dev/ttyUSB0`
3. 权限：`sudo chmod 666 /dev/ttyUSB0` 或配置 udev 规则

```bash
# udev 永久授权
echo 'SUBSYSTEM=="tty", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="7523", MODE="0666"' \
  | sudo tee /etc/udev/rules.d/99-ch340.rules
sudo udevadm control --reload-rules
```
