# 硬件配置

## UR5 / UR5e 协作机械臂

| 参数 | 值 |
|------|-----|
| 自由度 | 6 (旋转关节) |
| 有效负载 | 5 kg |
| 工作半径 | 850 mm |
| 重复精度 | ±0.03 mm |
| 通信接口 | Ethernet (Modbus TCP, RTDE) |
| 控制柜 IP | `192.168.10.174` |
| RTDE 端口 | TCP:30004 (控制指令, 500Hz) |
| ExternalControl 端口 | TCP:50002 (URCap, 仅做状态监听) |
| 供电 | 控制柜 220V AC |

## Robotiq 2F-140 自适应夹爪

| 参数 | 值 |
|------|-----|
| 行程 | 140 mm (全开) |
| 夹持力 | 20-235 N (可调) |
| 通信协议 | Modbus RTU (RS-485) |
| 默认 Modbus 地址 | 9 |
| 波特率 | 115200 |
| 串口设备 | `/dev/ttyUSB0` |
| 供电 | 外部 24V DC / 2A+ |

接线：

```
USB 转 RS-485               Robotiq 2F-140
   A (D+) ────────────────── RS-485 A
   B (D-) ────────────────── RS-485 B
                                 24V+ ─── 24V DC 电源
                                 GND  ─── 24V DC 电源
```

> 夹爪需要独立 24V 电源，USB 转 RS-485 仅提供数据线。UR5 控制柜能通过同一线缆同时供电和通信。

## Azure Kinect DK 相机

| 参数 | 值 |
|------|-----|
| 类型 | RGB-D (ToF 深度) |
| RGB 分辨率 | 1920x1080 |
| 深度分辨率 | 1024x1024 |
| 帧率 | 30 fps |
| 深度编码 | `32FC1` (米) |
| 彩色编码 | `bgra` |
| 接口 | USB-C (3.0) |
| ROS 2 驱动 | `azure_kinect_ros_driver` |

udev 规则需配置才能从非 root 用户访问。

## 上位机

| 参数 | 值 |
|------|-----|
| 型号 | tsingtech-Z590-UD |
| OS | Ubuntu 22.04 |
| GPU | NVIDIA RTX |
| CAN 适配器 | USB-CAN (SocketCAN) |

## 连接拓扑

```
上位机 (192.168.10.xxx)
  ├── USB-C ───────── Azure Kinect DK
  ├── Ethernet ────── UR5 控制柜 (192.168.10.174)
  │     ├── TCP:30004   RTDE 控制 (moveL/stopL)
  │     └── TCP:50002   ExternalControl URCap (状态监听)
  ├── USB-CAN ─────── Piper/CAN 机械臂 (备选)
  ├── USB/RS-485 ──── Robotiq 2F-140 (Modbus RTU, /dev/ttyUSB0)
  └── Ethernet/WiFi ─ 云端 VLM API / 本地 vLLM 服务器
```

## 上电检查清单

```
□ 控制柜 220V AC 已接，急停按钮释放
□ UR5 示教器显示 ExternalControl 程序已运行
□ ping 192.168.10.174 正常
□ Azure Kinect USB 已接，rqt_image_view 能看到彩色/深度图
□ 夹爪 24V DC 电源已接，/dev/ttyUSB0 存在
□ 工作区域无障碍物，归零路径安全
□ 如用 Piper 机械臂：can0 接口已配置且已 up
```
