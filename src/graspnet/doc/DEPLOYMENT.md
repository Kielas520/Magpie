# 完整部署指南

---

## 1. 环境搭建

### 一键安装

```bash
bash setup_env.sh
```

### 验证

```bash
conda activate graspnet-baseline
python -c "import torch, pointnet2._ext, knn_pytorch.knn_pytorch; from graspnetAPI import GraspGroup; print('OK')"
```

### 手动安装

见 [doc/QUICKSTART.md](QUICKSTART.md) 底部折叠区域。

---

## 2. 相机设置

### Azure Kinect

依赖：Azure Kinect Sensor SDK (`libk4a`) + `pyk4a`

**验证链路：**

```bash
# USB 3.0 检查（必须在 SuperSpeed 5000M 下）
lsusb -t

# SDK 验证
k4aviewer

# Python 验证
python -c "import pyk4a; print('pyk4a ok')"

# 项目内验证（单帧 demo）
bash run/command_demo_kinect_live.sh
```

**常见问题：**

| 症状 | 解决 |
|------|------|
| `libusb device(s) are all unavailable` | 安装 udev 规则后重新插拔（见 QUICKSTART） |
| `LIBUSB_ERROR_IO` / 段错误 | Kinect 必须在 USB 3.0 口（`lsusb -t` 看 5000M） |
| `k4a_device_open` 失败 | 关闭其他占用程序（`k4aviewer` 等），重新插拔 |
| SDK 获取不到内参 | 手动传入 `--fx --fy --cx --cy` |

### RealSense D435

依赖：`librealsense2` + `pyrealsense2`

**验证链路：**

```bash
# 设备识别
rs-enumerate-devices

# Python 验证
python -c "import pyrealsense2 as rs; print('pyrealsense2 ok')"

# 项目内质量检测
python tools/check_realsense_quality.py \
  --serial 420122070678 \
  --width 640 --height 480 --fps 30 \
  --aligned --show
```

---

## 3. 数据集准备（训练/评测需要，纯推理可跳过）

### 下载

从 [GraspNet 官网](https://graspnet.net/datasets.html) 下载：

| 数据包 | 用途 |
|--------|------|
| `scenes`（分 train/test split 卷） | 场景 RGB-D + 相机参数 |
| `models` | 对象网格模型（评测可视化用） |
| `grasp_label` | 抓取标注（训练必须） |
| `collision_label` | 碰撞标签（训练建议） |
| `tolerance` | 容忍度标签（训练建议，也可脚本生成） |

### 目录结构（期望）

```
DATASET_ROOT/
├── scenes/
│   ├── scene_0000/
│   ├── scene_0001/
│   └── ...
├── models/
├── grasp_label/
├── collision_label/
└── tolerance/
```

### 合并 split

```bash
mkdir -p DATASET_ROOT/scenes
# 解压各 train_* / test_* 后，将其中 scene_* 目录全部 mv 到 scenes/
for d in train_* test_*; do
  [ -d "$d" ] && mv "$d"/scene_* DATASET_ROOT/scenes/ 2>/dev/null || true
done
```

### 快速检查

```bash
ls DATASET_ROOT/scenes | head       # 应看到 scene_0000 等
bash run/command_test.sh            # 跑批量测试验证
```

### 预训练权重

- `checkpoint-rs.tar`：RealSense 相机训练
- `checkpoint-kn.tar`：Kinect 相机训练

放在项目根目录，或通过 `--checkpoint_path` 传入。

---

## 4. 手眼标定

GraspNet 输出在**相机坐标系**下，上机械臂前需要手眼标定得到 `T_base_cam`。

### 模式选择

| 模式 | 相机位置 | 标定板位置 |
|------|----------|------------|
| Eye-to-hand | 固定在工作台外 | 固定在机械臂末端 |
| Eye-in-hand | 固定在机械臂末端 | 固定在工作台面 |

### 启动（眼在手外示例）

```bash
# 工作空间：piper_ros/
cd piper_ros
source /opt/ros/noetic/setup.bash
source devel/setup.bash

# 使用 launch
roslaunch handeye_calibration_ros handeye_kinect_piper_eye_to_hand.launch
```

### 采集建议

- 末端在不同姿态（高度、俯仰、水平转角）下让相机看到板子
- 每组按 Enter 前确保机械臂已停稳
- 建议采集 15-25 组，覆盖常用工作距离
- 标定板尺寸需用尺子复核，误差直接进入结果

更多细节见 `handeye_noetic_ws/HANDEYE_REPRODUCTION.md`。

---

## 5. 训练与测试

### 训练

```bash
# 编辑 run/command_train.sh 指定 --dataset_root 和 --camera
bash run/command_train.sh
```

### 测试（预训练模型直接评测）

```bash
# 批量推理 + AP 评估
bash run/command_test.sh
```

输出：
- `dump_dir/scene_XXXX/camera/XXXX.npy`：每帧抓取结果
- `dump_dir/ap_{camera}.npy`：AP 评估指标

### 单帧可视化

```bash
bash run/command_vis_dump.sh
# 或手动指定参数
python tools/vis_dump_frame.py \
  --dataset_root DATASET_ROOT \
  --dump_dir logs/dump_rs_pretrained \
  --scene 100 --camera realsense --frame 0 --topk 50
```

---

## 6. 排障

| 症状 | 排查顺序 |
|------|----------|
| 推理无候选 `No grasp found` | ① 关闭碰撞过滤 `--collision_thresh 0` ② 放宽 ROI ③ 确保物体在相机 0.25-0.8m 范围 |
| 边缘大量误抓取框 | ① 缩小 ROI ② 减少 topk ③ 用 `check_realsense_quality.py` 检查深度质量 |
| 导入失败 | 确认 conda 环境激活、CUDA 扩展编译成功、graspnetAPI 已安装 |
| 相机打不开 | 检查是否被其他程序占用、USB 线连接、udev 权限 |
| 点云采样报错 `No valid workspace points` | 调整 ROI、确认深度图有有效数据 |
