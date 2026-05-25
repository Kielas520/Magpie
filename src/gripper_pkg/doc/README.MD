# Gripper Pkg — ChangingTek 夹爪 ROS2 控制包

通过 Modbus RTU 协议控制 ChangingTek 夹爪，订阅 `/gripper_cmd` 话题接收 `Float64` 指令。

- `0.0` — 夹取（闭合）
- `1.0` — 释放（张开）
- `0.0 ~ 1.0` — 线性插值到对应位置

## 前置条件

1. 确认 USB 串口设备已连接：

```bash
lsusb
```

输出中应包含 `QinHeng Electronics CH340 serial converter`。

2. 确认设备节点存在：

```bash
ls /dev/ttyUSB*
```

> 如果设备未出现，可能需要加载驱动或移除 brltty：
>
> ```bash
> sudo modprobe ch341
> sudo apt remove brltty   # brltty 会抢占 CH340 设备
> ```
> 然后重新插拔 USB。

3. 确认串口权限（二选一）：

```bash
# 临时
sudo chmod 666 /dev/ttyUSB0

# 永久（添加 udev 规则后拔插 USB 即生效）
echo 'SUBSYSTEM=="tty", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="7523", MODE="0666"' \
  | sudo tee /etc/udev/rules.d/99-ch340.rules
sudo udevadm control --reload-rules
```

## 编译

```bash
cd ~/baige_ws
colcon build --packages-select gripper_pkg
source install/setup.bash
```

## 运行

```bash
ros2 run gripper_pkg gripper_node
```

可通过参数自定义配置：

```bash
ros2 run gripper_pkg gripper_node --ros-args \
  -p serial_port:=/dev/ttyUSB0 \
  -p baudrate:=115200 \
  -p speed:=80 \
  -p force:=100
```

## 发送控制指令

```bash
# 夹取
ros2 topic pub --once /gripper_cmd std_msgs/msg/Float64 "{data: 0.0}"

# 释放
ros2 topic pub --once /gripper_cmd std_msgs/msg/Float64 "{data: 1.0}"

# 半开（50%）
ros2 topic pub --once /gripper_cmd std_msgs/msg/Float64 "{data: 0.5}"
```
