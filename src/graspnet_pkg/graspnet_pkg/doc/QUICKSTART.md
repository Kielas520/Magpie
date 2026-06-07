# 快速开始

设备序列号：`000008613612`（Azure Kinect）

---

## 一键配环境

```bash
bash setup_env.sh
```

验证安装：

```bash
conda activate graspnet-baseline
python -c "import torch, pointnet2._ext, knn_pytorch.knn_pytorch; from graspnetAPI import GraspGroup; print('OK')"
```

---

## 运行 Demo

### 实时推理（推荐，2D + 3D 同步显示）

```bash
conda activate graspnet-baseline
CUDA_VISIBLE_DEVICES=0 python run/demo_realtime.py \
  --checkpoint_path checkpoint-kn.tar \
  --camera kinect \
  --serial 000008613612 \
  --device_id 0 \
  --aligned \
  --depth_mode nfov_unbinned \
  --color_resolution 720p \
  --fps 30 \
  --roi 411,230,851,565 \
  --topk_3d 10 \
  --topk_2d 1
```

或一键启动：

```bash
bash run/command_demo_realtime.sh
```

按 `q` 键退出。

### 单帧推理（Kinect）

```bash
conda activate graspnet-baseline
CUDA_VISIBLE_DEVICES=0 python run/demo_kinect_azure.py \
  --checkpoint_path checkpoint-kn.tar \
  --serial 000008613612 \
  --device_id 0 \
  --aligned \
  --collision_thresh 0 \
  --depth_mode nfov_unbinned \
  --color_resolution 720p \
  --fps 30 \
  --roi 411,230,851,565 \
  --topk 10
```

或一键启动：

```bash
bash run/command_demo_kinect_live.sh
```

### 多物体聚类抓取

```bash
bash run/command_demo_kinect_multi.sh
```

### 离线示例图片（无需相机）

```bash
python run/demo.py --checkpoint_path checkpoint-kn.tar
```

---

## 手动安装（如果一键脚本失败）

<details>
<summary>展开手动步骤</summary>

### 1. Azure Kinect SDK

```bash
# 添加微软源（Ubuntu 20.04）
curl -fsSL https://packages.microsoft.com/keys/microsoft.asc | gpg --dearmor | sudo tee /etc/apt/keyrings/azure-kinect.gpg >/dev/null
echo "deb [arch=amd64 signed-by=/etc/apt/keyrings/azure-kinect.gpg] https://packages.microsoft.com/ubuntu/18.04/prod bionic main" | sudo tee /etc/apt/sources.list.d/azure-kinect.list
sudo apt-get update
sudo ACCEPT_EULA=Y DEBIAN_FRONTEND=noninteractive apt-get install -y libk4a1.4 libk4a1.4-dev k4a-tools
```

### 2. Conda 环境

```bash
conda create -n graspnet-baseline python=3.10 -y
conda activate graspnet-baseline
```

### 3. PyTorch（CUDA 12.1）

```bash
conda install pytorch==2.5.1 torchvision==0.20.1 pytorch-cuda=12.1 -c pytorch -c nvidia -y
```

### 4. pip 依赖

```bash
pip install -r requirements.txt
pip install tensorboard opencv-python pyk4a
pip install nvidia-cuda-cccl-cu12
```

### 5. CUDA 工具链 + 扩展编译

```bash
conda install -n graspnet-baseline cuda-nvcc=12.1 -c nvidia -y
conda install -n graspnet-baseline gxx_linux-64=9.5.0 -c conda-forge -y

# libcudart 符号链接
SITE="$(python -c 'import site; print(site.getsitepackages()[0])')"
ln -sf "${SITE}/nvidia/cuda_runtime/lib/libcudart.so.12" "${SITE}/nvidia/cuda_runtime/lib/libcudart.so"
ln -sf "${SITE}/nvidia/cuda_runtime/lib/libcudart.so.12" "${CONDA_PREFIX}/lib/libcudart.so"

# 编译
export CUDA_HOME="${CONDA_PREFIX}"
export PATH="${CONDA_PREFIX}/bin:${PATH}"
export CC="${CONDA_PREFIX}/bin/x86_64-conda-linux-gnu-gcc"
export CXX="${CONDA_PREFIX}/bin/x86_64-conda-linux-gnu-g++"
cd pointnet2 && python setup.py install && cd ..
cd knn && python setup.py install && cd ..
```

### 6. graspnetAPI

```bash
pip install graspnetAPI/
```

### 7. 兼容性修复

```bash
sed -i 's/from torch._six import container_abcs/import collections.abc as container_abcs/' dataset/graspnet_dataset.py
```

### 8. USB 权限（Kinect）

```bash
sudo tee /etc/udev/rules.d/99-k4a.rules >/dev/null <<'EOF'
SUBSYSTEM=="usb", ATTR{idVendor}=="045e", ATTR{idProduct}=="097a", MODE="0664", GROUP="plugdev"
SUBSYSTEM=="usb", ATTR{idVendor}=="045e", ATTR{idProduct}=="097b", MODE="0664", GROUP="plugdev"
SUBSYSTEM=="usb", ATTR{idVendor}=="045e", ATTR{idProduct}=="097c", MODE="0664", GROUP="plugdev"
SUBSYSTEM=="usb", ATTR{idVendor}=="045e", ATTR{idProduct}=="097d", MODE="0664", GROUP="plugdev"
SUBSYSTEM=="usb", ATTR{idVendor}=="045e", ATTR{idProduct}=="097e", MODE="0664", GROUP="plugdev"
EOF
sudo udevadm control --reload-rules
sudo udevadm trigger
# 重新插拔 Kinect
```

</details>

---

## 辅助工具

### ROI 可视化选择 `tools/vis_roi.py`

交互式拖拽选择工作区，确定 `--roi x1,y1,x2,y2` 参数：

```bash
conda activate graspnet-baseline
python tools/vis_roi.py --serial 000008613612 --aligned
```

操作：鼠标拖拽画选区 → 回车打印 ROI 坐标 → `q` 退出。

> **注意：所有脚本和工具都必须在 `graspnet-baseline` conda 环境下运行**，否则会报 `No module named 'pyk4a'` 等错误。

---

## 验证链路

```bash
conda activate graspnet-baseline

# 检查 Kinect 是否在 USB 3.0
lsusb -t  # Kinect 应在 Bus 02 SuperSpeed 5000M

# Python 导入自检
python -c "import pyk4a; print('pyk4a ok')"
python -c "import torch; print(torch.__version__, torch.cuda.is_available())"
```
