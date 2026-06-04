# conda 环境 `kielas` 配置指南

> 适用机器：Linux (tsingtech-Z590-UD, Ubuntu 22.04)  
> 目的：为Magpie项目创建独立的 conda 环境，避免与 base 环境冲突，解决 colcon build 缺少 `catkin_pkg`、`em` 等包的问题

---

## 背景

colcon build 报错 `ModuleNotFoundError: No module named 'catkin_pkg'` 和 `ModuleNotFoundError: No module named 'em'`。

根本原因：conda base 环境的 Python (`/home/tsingtech/miniconda3/bin/python3`) 的 site-packages 中没有这些包，而 ROS 2 是通过 apt 安装的，其 Python 依赖装在系统路径 (`/opt/ros/humble/lib/python3.10/site-packages`)，conda Python 默认找不到。

---

## 步骤

### 1. 检查当前环境

```bash
conda info --envs
python3 --version
ls /opt/ros/humble/lib/python3.10/site-packages
```

确保 `python3 --version` 输出 `3.10.x`（与 ROS 2 Humble 一致）。

### 2. 创建 conda 环境

```bash
conda create -n kielas python=3.10 -y
```

### 3. 激活并安装编译依赖

```bash
conda activate kielas

# ROS 2 编译必需
pip install catkin_pkg empy

# 项目运行时依赖
pip install tiktoken python-dotenv openai "numpy<2" rich Pillow looptick pyzmq minimalmodbus scipy

# 构建工具
pip install colcon-common-extensions
```

### 4. 配置自动加载 ROS 2 环境

让 `kielas` 环境激活时自动挂载 ROS 2 路径和环境变量：

```bash
mkdir -p ~/miniconda3/envs/kielas/etc/conda/activate.d

cat > ~/miniconda3/envs/kielas/etc/conda/activate.d/ros2_humble.sh << 'EOF'
#!/bin/bash
source /opt/ros/humble/setup.bash
export PYTHONPATH=/opt/ros/humble/lib/python3.10/site-packages:$PYTHONPATH
export ROS_DOMAIN_ID=211
EOF
```

> 之后每次 `conda activate kielas` 即自动拥有 ROS 2 环境。

### 5. 编译验证

```bash
conda activate kielas
cd ~/synapath_ros_multimodal/synapath_ros_multimodal_control
colcon build --symlink-install
source install/setup.bash
```

> **注意：** 如 `orbbec_camera` 编译报 `cannot find -lOrbbecSDK`，需先创建符号链接：
> ```bash
> cd src/camera_driver_pkg/OrbbecSDK_ROS2/orbbec_camera/SDK/lib/x64
> ln -sf libOrbbecSDK.so.2 libOrbbecSDK.so
> ```
> 然后重新编译。详见 [README.md → 9.1 编译问题](../../README.md#91-编译问题)。

### 6. 如仍有 ModuleNotFoundError

按报错提示逐个 pip install 即可，常见还可能缺少的有：

```bash
pip install lark-parser ifcfg rosdep
```

---

## 原理总结

| 报错 | 原因 | 解决 |
|------|------|------|
| `ModuleNotFoundError: No module named 'catkin_pkg'` | conda site-packages 无此包 | `pip install catkin_pkg` |
| `ModuleNotFoundError: No module named 'em'` | empy 是 rosidl_adapter 依赖 | `pip install empy` |
| conda Python 找不到 `rclpy` 等 ROS 包 | ROS 包由 apt 安装在系统路径 | `PYTHONPATH` 指向 `/opt/ros/humble/lib/python3.10/site-packages` |

---

*最后更新：2026-05-28*
