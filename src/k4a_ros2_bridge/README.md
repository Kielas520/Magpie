# K4A ROS 2 Bridge

Azure Kinect DK → ROS 2 视频流桥接（C++，原生 K4A SDK）。

---

## 环境配置

### 1. Azure Kinect Sensor SDK

```bash
# 微软官方 apt 源（Ubuntu 22.04）
curl -sSL https://packages.microsoft.com/keys/microsoft.asc | sudo apt-key add -
sudo apt-add-repository https://packages.microsoft.com/ubuntu/22.04/prod
sudo apt update
sudo apt install -y libk4a1.4-dev
```

安装后：
- 头文件: `/usr/include/k4a/k4a.h`
- 动态库: `/usr/lib/x86_64-linux-gnu/libk4a.so`
- 设备规则: `/etc/udev/rules.d/99-k4a.rules`

### 2. OpenCV

```bash
sudo apt install -y libopencv-dev
```

### 3. ROS 2 Humble

https://docs.ros.org/en/humble/Installation.html

### 4. 编译

```bash
cd ~/magpie
colcon build --packages-select k4a_ros2_bridge --symlink-install
source install/setup.bash
```

---

## 启动

```bash
ros2 launch k4a_ros2_bridge k4a_bridge.launch.py
# 带参数:
ros2 launch k4a_ros2_bridge k4a_bridge.launch.py color_resolution:=1080P fps:=30
```

Topic:
- `/camera/color/image_raw` — `sensor_msgs/Image` (bgr8)
- `/camera/depth/image_raw` — `sensor_msgs/Image` (16UC1, 对齐到彩色视角)
- `/camera/color/camera_info` — `sensor_msgs/CameraInfo`
- `/camera/depth/camera_info` — `sensor_msgs/CameraInfo`

---

## 依赖关系

| 依赖 | 来源 | 用途 |
|------|------|------|
| `libk4a.so` | Microsoft apt 源 | 图像采集、深度变换、标定 |
| OpenCV | Ubuntu 系统源 | BGRA→BGR 颜色转换 |
| rclcpp, sensor_msgs | ROS 2 Humble | 节点框架、话题发布 |
