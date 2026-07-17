# Magpie 环境迁移记录

> 从 kie-space 硬盘迁移 joblab 到新机器。原机器用户 `tsingtech`，新机器 `zun`。

## 机器信息

| 项 | 值 |
|----|-----|
| OS | Ubuntu 22.04.5 LTS (Jammy) |
| Kernel | x86_64 |
| GPU | NVIDIA GeForce RTX 4090, Driver 595, CUDA 13.2 |
| RAM | 15 GB |
| Disk | /dev/sda2 916G (589G free) |
| Python | 3.10.20 (kielas conda env) |

## 迁移步骤 & 踩坑记录

### 1. ROS 2 Humble 安装

```bash
# 添加 ROS 2 源
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
  -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=amd64 signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] \
  http://packages.ros.org/ros2/ubuntu jammy main" \
  | sudo tee /etc/apt/sources.list.d/ros2.list
sudo apt update
sudo apt install -y ros-humble-desktop python3-colcon-common-extensions
```

**坑**：安装 `ros-humble-desktop` 会拉入 280+ 个包，耗时较长但一步到位。

### 2. conda 环境迁移

**方案**：直接从 `kielas_env.tar.gz` 解压到 `~/miniconda3/envs/kielas/`。

**坑 1 — shebang 硬编码路径**：解压后 201 个文件的 shebang 指向旧路径 `/home/tsingtech/miniconda3/envs/kielas/`。需要批量替换：

```bash
grep -rIl '/home/tsingtech/miniconda3/envs/kielas' ~/miniconda3/envs/kielas/ \
  | xargs sed -i 's|/home/tsingtech/miniconda3/envs/kielas|/home/zun/miniconda3/envs/kielas|g'
```

同时修复 conda-meta 和 dist-info 中的 64 处 `/home/tsingtech` 引用。

**坑 2 — 缺失依赖**：环境复制后若干 pip 包未携带依赖：

| 包 | 原因 |
|----|------|
| `typing_extensions` | torch 2.5 需要但未声明为依赖 |
| `fsspec` | torch 2.5 需要 |
| `cffi` | jpeg4py / OSTrack 需要 |
| `requests`, `httpcore`, `httpx` | modelscope / huggingface_hub 需要 |
| `tqdm` | open3d / Cutie 需要 |

```bash
pip install typing_extensions fsspec cffi requests httpcore httpx tqdm
```

**坑 3 — jpeg4py 编译扩展**：从旧机器复制的 `.so` 文件在新系统上不兼容。需要 `--force-reinstall`：

```bash
pip install jpeg4py==0.1.4 --force-reinstall --no-deps
```

### 3. conda 与 ROS 2 的 Python 版本冲突

原 `.bashrc` 中 `conda init` 会自动把 conda base 的 Python 3.13 加入 PATH。ROS 2 Humble 的构建工具链需要 Python 3.10（系统 Python）。

**解决**：禁用 conda base 自动激活，改为自动激活 kielas（Python 3.10）：

```bash
conda config --set auto_activate_base false
```

在 `.bashrc` 中替换 conda init 块为：

```bash
source ~/miniconda3/etc/profile.d/conda.sh
conda activate kielas
```

> 注意：cmake 缓存会记住第一次运行时的 Python 路径。如果切换过 Python 版本，必须 `rm -rf build install` 清缓存再编译。

### 4. 项目编译

**坑 4 — 缺失 ROS 包依赖**：`magpie_interfaces` 编译时需要 `vision_msgs`，但 `ros-humble-desktop` 不包含它：

```bash
sudo apt install -y ros-humble-vision-msgs
```

**坑 5 — empy 版本冲突**：conda base 的 pip 曾安装 empy 4.x，ROS 2 需要 empy 3.x。卸载 pip 版本，用 apt 系统包：

```bash
pip uninstall -y empy
sudo apt install -y python3-empy python3-catkin-pkg
```

**编译命令**（必须在 kielas 环境激活后执行）：

```bash
source /opt/ros/humble/setup.bash
cd ~/magpie
colcon build --symlink-install --packages-select magpie_interfaces
source install/setup.bash
colcon build --symlink-install
```

### 5. OSTrack（视觉追踪）

**坑 6 — PyTorch 2.x 兼容性**：
- `torch._six` 在 PyTorch 2.x 中已移除。修改 `lib/train/data/loader.py`：将 `from torch._six import string_classes, int_classes` 改为硬编码 `string_classes = (str, bytes); int_classes = int`

**坑 7 — visdom 导入失败**：visdom 仅用于训练可视化，推理不需要。修改 `lib/test/tracker/basetracker.py`：将 `from lib.vis.visdom_cus import Visdom` 改为 `try/except ImportError`

**坑 8 — device 参数缺失**：Magpie 的 tracking_pkg 给 `OSTrack.__init__` 传了 `device=` 参数，但上游 OSTrack 不支持。修改 `lib/test/tracker/ostrack.py`：将硬编码 `.cuda()` 改为 `.to(device)`

**坑 9 — 模型权重下载**：通过 modelscope 下载：

```bash
python -c "
from modelscope.hub.snapshot_download import snapshot_download
snapshot_download('damo/cv_vitb_video-single-object-tracking_ostrack')
"
```

### 6. Azure Kinect (libk4a)

**坑 10 — Microsoft 软件源已下线**：
- 微软已从 Ubuntu 22.04 的软件源中移除 libk4a 包
- 必须从旧 Ubuntu 18.04 源下载 .deb 文件
- 安装时需要 EULA 许可，用 `ACCEPT_EULA=Y` 环境变量绕过交互弹窗：

```bash
wget https://packages.microsoft.com/ubuntu/18.04/prod/pool/main/libk/libk4a1.4/libk4a1.4_1.4.1_amd64.deb
wget https://packages.microsoft.com/ubuntu/18.04/prod/pool/main/libk/libk4a1.4-dev/libk4a1.4-dev_1.4.1_amd64.deb
sudo ACCEPT_EULA=Y dpkg -i libk4a1.4_1.4.1_amd64.deb libk4a1.4-dev_1.4.1_amd64.deb
```

> 不使用 ROS 的 azure_kinect_ros_driver，直接通过 pyk4a pip 包控制相机。

### 7. SSH 配置

从旧机器迁移 `ssh_config`，合并到 `~/.ssh/config`：

```
Host 192.168.10.242
  HostName 192.168.10.242
  User bodyai2
  Port 48097
```

## 路径对照表

| 旧机器 (tsingtech) | 新机器 (zun) |
|----|----|
| `/home/tsingtech/miniconda3/envs/kielas` | `/home/zun/miniconda3/envs/kielas` |
| `/home/tsingtech/Magpie` | `/home/zun/magpie` |
| `/home/tsingtech/handeye_calibration` | `/home/zun/handeye_ws` |
| `/home/tsingtech/OSTrack` | `/home/zun/OSTrack` |
| `/home/tsingtech/Azure_Kinect_ROS_Driver` | 不需要（用 pyk4a） |

## 已知未解决的问题

1. **thinplate**：`requirements.txt` 中列出但 PyPI 上不存在，为 Cutie 的训练依赖，推理不需要
2. **knn-pytorch**：kielas_env.yml 中列出但已从 PyPI 下架/私有，环境通过 tar.gz 携带了已编译版本
3. **graspnetapi numpy 版本冲突**：要求 `numpy==1.23.0`，环境中实际为 `numpy==2.2.6`，运行时会打印警告但未发现功能异常
