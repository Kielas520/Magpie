# gripper_pkg — 夹爪控制

## 概述

`gripper_pkg` 通过 **Modbus RTU** 协议控制夹爪。支持两种夹爪：

| 夹爪类型 | 驱动模块 | 指令话题 | 通信 |
|---------|---------|---------|------|
| ChangingTek | `gripper_node` / `claw_agent.py` | `/gripper_cmd` (Float64) | Modbus RTU FC6 |
| Robotiq 2F-140 | `robotiq_2f140_node` / `robotiq_2f140_agent.py` | `/gripper` (Bool) | Modbus RTU FC16 |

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

---

## Robotiq 2F-140 夹爪

### 概述

`robotiq_2f140_node` 通过 **Modbus RTU (FC16)** 协议控制 Robotiq 2F-140 夹爪。订阅 `/gripper` (Bool)，`true`=夹取，`false`=释放。定时发布 `/gripper_status` (String) 显示当前状态。

### 文件结构

```
gripper_pkg/gripper_pkg/
├── robotiq_2f140_node.py     # ROS 2 节点
└── robotiq_2f140_agent.py    # Modbus RTU 驱动
```

### 启动

```bash
ros2 run gripper_pkg robotiq_2f140_node
# 或指定参数
ros2 run gripper_pkg robotiq_2f140_node \
  --ros-args -p serial_port:=/dev/ttyUSB0 \
  -p baudrate:=115200 \
  -p grip_position:=200
```

### 测试

```bash
# 张开
ros2 topic pub /gripper std_msgs/msg/Bool "{data: false}" --once
# 夹取
ros2 topic pub /gripper std_msgs/msg/Bool "{data: true}" --once
```

### 参数

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `serial_port` | `/dev/ttyUSB0` | 串口设备路径 |
| `baudrate` | 115200 | 波特率 |
| `slave_address` | 9 | Modbus 从站地址 |
| `speed` | 128 | 运动速度 (0-255) |
| `force` | 128 | 夹持力 (0-255) |
| `grip_position` | 200 | 夹取目标位置 (0-255, 0=开, 255=闭) |
| `retry_interval` | 2.0 | 串口重试间隔 (s) |

### Launch 集成

在 `full_pipeline_ur5.launch.py` 中已集成：

```python
Node(
    package='gripper_pkg',
    executable='robotiq_2f140_node',
    name='robotiq_2f140_node',
    output='screen',
    parameters=[{'serial_port': '/dev/ttyUSB0', 'baudrate': 115200,
                 'slave_address': 9, 'speed': 128, 'force': 128}],
),
```

### 协议来源

本实现基于 ros-industrial 官方 Robotiq Modbus RTU 驱动源码：
- [`robotiq_2f_gripper_control/baseRobotiq2FGripper.py`](https://github.com/ros-industrial/robotiq/blob/kinetic-devel/robotiq_2f_gripper_control/src/robotiq_2f_gripper_control/baseRobotiq2FGripper.py)
- [`robotiq_modbus_rtu/comModbusRtu.py`](https://github.com/ros-industrial/robotiq/blob/kinetic-devel/robotiq_modbus_rtu/src/robotiq_modbus_rtu/comModbusRtu.py)

### Modbus 寄存器映射

**写入命令 (FC16, 起始地址 0x03E8, 3 个寄存器 = 6 字节):**

| Modbus 地址 | 字节索引 | 内容 | 说明 |
|-------------|---------|------|------|
| 0x03E8 | byte0 (高位) | `rACT + (rGTO << 3) + (rATR << 4)` | 控制字节 |
| 0x03E8 | byte1 (低位) | 0 | 保留 |
| 0x03E9 | byte2 (高位) | 0 | 保留 |
| 0x03E9 | byte3 (低位) | **rPR** | 目标位置 (0-255) |
| 0x03EA | byte4 (高位) | **rSP** | 速度 (0-255) |
| 0x03EA | byte5 (低位) | **rFR** | 力 (0-255) |

> **注意:** 只写 3 个寄存器 (0x03E8-0x03EA)，不要多写。

**控制字节 (byte0) 位定义:**
```
bit 0:   rACT  — 激活夹爪 (1=激活)
bit 3:   rGTO  — 触发运动 (1=运动)   ← 不是 bit 1!
bit 4:   rATR  — 自动释放 (1=启用)
```

**写入示例 (Python):**
```python
byte0 = rACT + (rGTO << 3) + (rATR << 4)  # 激活+运动 = 1 + 8 = 9
reg_0x03E8 = (byte0 << 8) | 0              # 0x0900
reg_0x03E9 = position                       # 例: 200 = 0x00C8
reg_0x03EA = (speed << 8) | force           # 例: 0x8080 (speed=128, force=128)
# 写入命令:
#   write_registers(0x03E8, [0x0900, 200, 0x8080], unit=9)
```

**读取状态 (FC3, 起始地址 0x07D0, 3 个寄存器 = 6 字节):**

| Modbus 地址 | 字节索引 | 内容 | 说明 |
|-------------|---------|------|------|
| 0x07D0 | byte0 (高位) | gACT(bit0), gGTO(bit3), gSTA(bits4-5), gOBJ(bits6-7) | 状态字节 |
| 0x07D0 | byte1 (低位) | — | 保留 |
| 0x07D1 | byte2 (高位) | **gFLT** | 故障码 |
| 0x07D1 | byte3 (低位) | **gPR** | 目标位置回显 |
| 0x07D2 | byte4 (高位) | **gPO** | 实际位置 |
| 0x07D2 | byte5 (低位) | **gCU** | 电流 (mA) |

**状态字节 (byte0) 位定义:**
```
bit 0:   gACT  — 0=未激活, 1=已激活
bit 3:   gGTO  — 0=停止, 1=运动中
bits 4-5: gSTA — 0=复位, 1=激活中, 2=已激活, 3=模式切换
bits 6-7: gOBJ — 0=无物体, 1=物体接近, 2=物体抓取, 3=保留
```

**故障码 (gFLT):**
| 值 | 含义 |
|----|------|
| 0 | 无故障 |
| 5 | 通信超时 |
| 7 | 电机过流 |
| 8 | 电机过热 |
| 9 | 激活失败 |
| 10 | 位置指令超限 |
| 11 | 电源欠压 |

**读取示例 (Python):**
```python
response = read_holding_registers(0x07D0, 3, unit=9)
byte0 = (response[0] >> 8) & 0xFF
byte2 = (response[1] >> 8) & 0xFF
byte3 = response[1] & 0xFF
byte4 = (response[2] >> 8) & 0xFF
byte5 = response[2] & 0xFF
gACT = (byte0 >> 0) & 1
gGTO = (byte0 >> 3) & 1
gSTA = (byte0 >> 4) & 3
gOBJ = (byte0 >> 6) & 3
gFLT = byte2
gPR  = byte3   # 目标位置回显
gPO  = byte4   # 实际位置
gCU  = byte5   # 电流
```

### 硬件接线

Robotiq 2F-140 使用 4 芯线缆:

| 线色 (典型) | 信号 | 说明 |
|------------|------|------|
| 红 | 24V+ | 电源正极 (需外部 24V DC 2A+) |
| 黑 | GND | 电源地 |
| 白 (或黄) | RS-485 A (D+) | 数据正 |
| 蓝 (或绿) | RS-485 B (D-) | 数据负 |

> **重要：** USB 转 RS-485 适配器只提供数据线，夹爪需要**独立 24V 电源**。不能只靠 USB 供电。

```
USB 转 RS-485            Robotiq 2F-140
┌──────────┐             ┌──────────────┐
│ A (D+)   ├─────────────┤ RS-485 A     │
│ B (D-)   ├─────────────┤ RS-485 B     │
└──────────┘             │              │
                         │ 24V+ ─── 24V DC 电源 (2A+) │
                         │ GND  ─── 24V DC 电源     │
                         └──────────────┘
```

### 硬件检查

如果夹爪不动作，按以下顺序排查:

1. **24V 电源** — 确认电源适配器输出 24V，电流 ≥ 2A
2. **指示灯** — 发送指令时指示灯变化说明通信正常
3. **RS-485 接线** — 尝试对调 A/B 线
4. **Modbus 地址** — 默认 9，可通过 DIP 开关配置
5. **波特率** — 默认 115200，也可设为 9600/19200/38400/57600
6. **固件版本** — 确认夹爪支持 Modbus RTU 协议
7. **断电重启** — 完全断电 10 秒后重新上电

### 与 UR5 控制柜的区别

之前通过 UR5 控制柜能控制，原因:
- UR5 控制柜内置了 Robotiq 驱动/URCap，会发送正确的初始化序列
- UR5 通过同一根线缆同时提供 24V 电源和 RS-485 通信

换成 PC + USB 转 RS-485 后需要额外保证 24V 供电，且驱动需自行实现初始化流程。
