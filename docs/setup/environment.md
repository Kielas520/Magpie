# 开发环境配置

> 适用：Linux (Ubuntu 22.04) + ROS 2 Humble  
> 目标：为 Magpie 项目创建独立 conda 环境，配置 colcon build 依赖

## 系统要求

- **OS**: Ubuntu 22.04 (x86_64)
- **ROS 2**: Humble Hawksbill (apt 安装)
- **Python**: 3.10（与 ROS 2 Humble 一致）
- **GPU**: NVIDIA + CUDA 11.8+ (VLM / FoundationPose 推理用，可选)

## 创建 conda 环境

```bash
conda create -n magpie python=3.10 -y
conda activate magpie
```

## 安装依赖

```bash
# ROS 2 系统包 (apt)
xargs -a requirements_ros.txt sudo apt install -y

# Python pip 依赖
pip install -r requirements.txt
```

## 自动加载 ROS 2 环境

每次 `conda activate magpie` 时自动挂载 ROS 2 路径：

```bash
mkdir -p ~/miniconda3/envs/magpie/etc/conda/activate.d

cat > ~/miniconda3/envs/magpie/etc/conda/activate.d/ros2_humble.sh << 'EOF'
#!/bin/bash
source /opt/ros/humble/setup.bash
export PYTHONPATH=/opt/ros/humble/lib/python3.10/site-packages:$PYTHONPATH
export ROS_DOMAIN_ID=211
EOF
```

## 编译

```bash
conda activate magpie
cd ~/Magpie
colcon build --symlink-install
source install/setup.bash
```

## 验证

```bash
# 确认 ROS 2 可用
ros2 node list

# 确认 Python 能找到 ROS 2 包
python3 -c "import rclpy; print('OK')"

# 确认 RTDE 库已安装
python3 -c "import rtde_control; print('OK')"

# 确认 VLM 可用 (需配置 .env 中的 API Key)
python3 -c "from openai import OpenAI; print('OK')"
```

## 常见问题

| 报错 | 原因 | 解决 |
|------|------|------|
| `ModuleNotFoundError: catkin_pkg` | conda site-packages 缺少编译工具 | `pip install catkin_pkg empy` |
| `ModuleNotFoundError: rclpy` | ROS 2 apt 包路径不在 PYTHONPATH | 添加 ROS 2 site-packages 到 PYTHONPATH |
| `cannot find -lOrbbecSDK` | Orbbec SDK 的 .so 未创建符号链接 | `ln -sf libOrbbecSDK.so.2 libOrbbecSDK.so` (在 SDK/lib/x64/) |
| `import rtde_control` 失败 | ur-rtde 未安装 | `pip install ur-rtde` |
| VLM 调用失败 | .env API Key 未配置 | 在项目根目录创建 `.env` 文件，设置 `TONGYI_API_KEY` / `ZHIPU_API_KEY` |
