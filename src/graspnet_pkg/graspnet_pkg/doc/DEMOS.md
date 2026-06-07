# Demo 脚本说明

所有 demo 均需预训练权重文件 `checkpoint-kn.tar`（Kinect）或 `checkpoint-rs.tar`（RealSense）在项目根目录。

> **前置条件：必须先在 `graspnet-baseline` conda 环境下运行**：
> ```bash
> conda activate graspnet-baseline
> ```
> 使用一键脚本（`bash run/command_*.sh`）时会自动激活，无需手动操作。

---

## 1. 实时推理 `run/demo_realtime.py`（推荐）

连续采集 + 逐帧推理，**2D 图像叠加最优抓取矩形 + 3D 点云显示夹爪**同步更新。

**启动：**

```bash
bash run/command_demo_realtime.sh
```

或手动：

```bash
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

关键参数：

| 参数 | 说明 |
|------|------|
| `--camera` | `kinect` 或 `realsense` |
| `--roi` | 图像工作区裁剪 `x1,y1,x2,y2` |
| `--topk_3d` | 3D 窗口显示的夹爪数量（红=最优，绿=其余） |
| `--topk_2d` | 2D 图像绘制的矩形数量 |
| `--no_3d` / `--no_2d` | 关闭对应窗口 |

按 `q` 键退出。

---

## 2. Kinect 单帧 `run/demo_kinect_azure.py`

采集一帧、推理、Open3D 显示后退出。

**启动：**

```bash
bash run/command_demo_kinect_live.sh
```

或手动：

```bash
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
  --topk 10 \
  --dump_dir logs/dump_live_kinect \
  --frame_id 0
```

关键参数：

| 参数 | 说明 |
|------|------|
| `--collision_thresh` | 碰撞过滤阈值，`0` = 关闭 |
| `--topk` | 显示的候选抓取数量 |
| `--dump_dir` | 保存 `.npy` 结果的目录 |
| `--no_vis` | 不弹 Open3D 窗口（适合批量测试） |
| `--fx/--fy/--cx/--cy` | 手动内参（SDK 获取失败时） |

---

## 3. Kinect 多物体聚类 `run/demo_kinect_multi_object.py`

空间聚类将抓取候选分组，每个聚类（物体）输出一个最佳位姿，不同物体不同颜色。

**启动：**

```bash
bash run/command_demo_kinect_multi.sh
```

或手动：

```bash
CUDA_VISIBLE_DEVICES=0 python run/demo_kinect_multi_object.py \
  --checkpoint_path checkpoint-kn.tar \
  --serial 000008613612 \
  --device_id 0 \
  --aligned \
  --collision_thresh 0 \
  --depth_mode nfov_unbinned \
  --color_resolution 720p \
  --fps 30 \
  --roi 411,230,851,565 \
  --cluster_dist 0.10 \
  --cluster_candidates 300 \
  --max_objects 10 \
  --per_object_topk 10
```

关键参数：

| 参数 | 说明 |
|------|------|
| `--cluster_dist` | 聚类距离阈值（米），大→合并物体，小→拆分物体 |
| `--cluster_candidates` | 参与聚类的候选数 |
| `--per_object_topk` | 每个物体显示的抓取数 |
| `--max_objects` | 最多输出几个物体 |
| `--best_non_collision_first` | 每物体最优优先选非碰撞候选 |

---

## 4. RealSense D435 `run/demo_realsense_d435.py`

Intel RealSense D435 单帧 demo，与 Kinect 版流程相同。

**启动：**

```bash
CUDA_VISIBLE_DEVICES=0 python run/demo_realsense_d435.py \
  --checkpoint_path checkpoint-rs.tar \
  --serial 420122070678 \
  --width 1280 --height 720 --fps 30 \
  --roi 120,80,520,420 \
  --topk 10 \
  --collision_thresh 0.02 \
  --dump_dir logs/dump_live_realsense \
  --frame_id 0
```

---

## 5. 离线示例图片 `run/demo.py`

无需相机，从 `doc/example_data/` 读取预存图片推理。

**启动：**

```bash
python run/demo.py --checkpoint_path checkpoint-kn.tar
```

或：

```bash
bash run/command_demo.sh
```

如需用自己的图片，修改 `run/demo.py` 中 `get_and_process_data()` 的路径，参考 `doc/example_data/` 的数据格式。

---

## 辅助工具

### ROI 可视化 `tools/vis_roi.py`

交互式选择工作区 ROI：

```bash
conda activate graspnet-baseline
python tools/vis_roi.py --serial 000008613612 --aligned
```

鼠标拖拽选区 → 回车打印 `--roi x1,y1,x2,y2` → `q` 退出。

### Dump 可视化 `tools/vis_dump_frame.py`

```bash
bash run/command_vis_dump.sh
```

---

## 排障速查

| 症状 | 原因 | 解决 |
|------|------|------|
| `No grasp found after post processing` | objectness 全零 或 碰撞过滤太强 | 关闭碰撞过滤 `--collision_thresh 0`，缩小 ROI，检查点云质量 |
| 边缘大量误抓取框 | ROI 范围太大 | 用 `tools/vis_roi.py` 重新标定 ROI |
| `No module named 'pyk4a'` | 未激活正确 conda 环境 | `conda activate graspnet-baseline` |


---

## 窗口操作

| 操作 | 按键 |
|------|------|
| 退出（实时 demo） | 在 OpenCV 窗口按 `q` |
| 退出（单帧 demo） | 关闭 Open3D 窗口 |
| 3D 旋转 | 鼠标左键拖拽 |
| 3D 缩放 | 鼠标滚轮 |
