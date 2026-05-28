# Camera Driver Package

本文件夹包含 Orbbec（奥比中光）相机的 ROS 2 驱动包。

---

| 项目 | 信息 |
|------|------|
| **文档版本** | v1.0.0 |
| **作者** | Oscar |
| **联系方式** | happydrones123@gmail.com |
| **更新日期** | 2026-01-30 |
| **OrbbecSDK_ROS2 版本** | v2.7.2 |
| **SDK 分支** | v2-main |
| **SDK Commit** | b9f3665 |

---

## 目录结构

```
camera_driver_pkg/
└── OrbbecSDK_ROS2/           # Orbbec 官方 ROS 2 SDK
    ├── orbbec_camera/        # 主相机驱动包
    ├── orbbec_camera_msgs/   # 自定义消息和服务定义
    └── orbbec_description/   # URDF 模型和可视化配置
```

## 包含的 ROS 2 包

| 包名 | 功能 |
|------|------|
| `orbbec_camera` | 相机驱动节点，发布图像、深度、点云等话题 |
| `orbbec_camera_msgs` | 自定义消息类型（IMU、设备信息等） |
| `orbbec_description` | 相机 URDF 模型，用于 RViz 可视化和 TF 发布 |

## 支持的相机型号

- Gemini 330 系列
- Gemini 2 / 2L
- Femto / Femto Bolt / Femto Mega
- Astra 2
- 等更多型号

## 安装(从源码安装)

### 1. 安装系统依赖

```bash
sudo apt install libgflags-dev nlohmann-json3-dev \
ros-$ROS_DISTRO-image-transport ros-${ROS_DISTRO}-image-transport-plugins ros-${ROS_DISTRO}-compressed-image-transport \
ros-$ROS_DISTRO-image-publisher ros-$ROS_DISTRO-camera-info-manager \
ros-$ROS_DISTRO-diagnostic-updater ros-$ROS_DISTRO-diagnostic-msgs ros-$ROS_DISTRO-statistics-msgs ros-$ROS_DISTRO-xacro \
ros-$ROS_DISTRO-backward-ros libdw-dev libssl-dev mesa-utils libgl1 libgoogle-glog-dev
```


### 2. 配置 udev 规则（解决 USB 权限问题）

```bash

cd  ~/ros2_ws/src/OrbbecSDK_ROS2/orbbec_camera/scripts
sudo bash install_udev_rules.sh
sudo udevadm control --reload-rules && sudo udevadm trigger
```

**注意**：设置后需要重新插拔相机或重启电脑。


### 3.获取源码并安装

```bash
cd ~/ros2_ws/src
git clone https://github.com/orbbec/OrbbecSDK_ROS2.git
cd OrbbecSDK_ROS2
git checkout v2-main
cd ~/ros2_ws

colcon build --packages-select orbbec_camera orbbec_camera_msgs orbbec_description --event-handlers console_direct+ --cmake-args -DCMAKE_BUILD_TYPE=Release
```


## 使用方法

```bash
source ~/Ruckig_ws/install/setup.bash
```

### 启动单相机

```bash
ros2 launch orbbec_camera gemini_330_series.launch.py
```

### 启动指定配置
￼
￼


```bash
ros2 launch orbbec_camera gemini_330_series.launch.py \
    enable_point_cloud:=true \
    enable_colored_point_cloud:=true
```

### 查看可用话题

```bash
ros2 topic list | grep camera
```

常见话题：
- `/camera/color/image_raw` - RGB 图像
- `/camera/depth/image_raw` - 深度图像
- `/camera/depth/points` - 点云数据
- `/camera/imu` - IMU 数据

### 使用 RViz 可视化

```bash
ros2 launch orbbec_camera gemini_330_series.launch.py \
    enable_point_cloud:=true
# 另开终端
￼
￼

```
failed to open usb device! error: OB_USB_STATUS_ACCESS
```

请按照上述「配置 udev 规则」步骤操作，然后重启或重新插拔相机。

### 找不到相机

```bash
# 检查 USB 设备
lsusb | grep -i orbbec
```

## 参考链接

- [OrbbecSDK_ROS2 官方文档](https://github.com/orbbec/OrbbecSDK_ROS2)
- [Orbbec 官网](https://www.orbbec.com/)

---

## 版权声明

© 2026 Oscar. All Rights Reserved.

如有问题或建议，请联系：happydrones123@gmail.com
