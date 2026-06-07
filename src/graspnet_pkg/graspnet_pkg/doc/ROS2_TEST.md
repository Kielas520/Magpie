# GraspNet 测试文档

三终端启动，仅测 graspnet，不需要全管线。

---

## 前置条件

- ROS 2 Humble 环境、kielas conda 环境
- 标定 `_cambase.json` 已生成（`tools/convert_calibration.py`）
- `checkpoint-kn.tar` 已通过 `setup.py` 安装到 pkg share 目录

---

## 构建

```bash
cd ~/Magpie && source /opt/ros/humble/setup.bash && conda activate kielas
colcon build --packages-select graspnet_pkg --symlink-install
source install/setup.bash
```

> 改过 node 源码后若错误没变化，运行 `colcon build --packages-select graspnet_pkg --symlink-install --cmake-force-configure` 强制重建。

---

## 启动（三个终端，按顺序）

### 终端 1：Kinect 驱动

> 必须先停掉旧的 Kinect 进程再启动，否则参数不生效。

```bash
source /opt/ros/humble/setup.bash
source ~/Magpie/install/setup.bash

ros2 run azure_kinect_ros_driver node --ros-args \
  -p depth_enabled:=true -p depth_unit:=32FC1 \
  -p color_enabled:=true -p color_format:=bgra -p color_resolution:=1080P \
  -p fps:=30 -p point_cloud:=false -p rgb_point_cloud:=false \
  -r rgb/image_raw:=/camera/color/image_raw \
  -r rgb/camera_info:=/camera/color/camera_info \
  -r depth_to_rgb/image_raw:=/camera/depth/image_raw \
  -r depth_to_rgb/camera_info:=/camera/depth/camera_info
```

### 终端 2：标定 TF

```bash
source /opt/ros/humble/setup.bash
source ~/Magpie/install/setup.bash

ros2 run object_pose_pkg calibration_visualizer --ros-args \
  -p "calibration_json:=$(ros2 pkg prefix object_pose_pkg)/share/object_pose_pkg/json/2026-06-03_22-33-07_calibration_cambase.json" \
  -p camera_frame:=camera_base
```

期望输出：
```
Loaded calibration from .../_cambase.json
  Published static TF: base_link → camera_base
  Position: [0.01, -0.85, 0.58]
CalibrationVisualizer started
```

### 终端 3：graspnet + Open3D

```bash
source /opt/ros/humble/setup.bash
source ~/Magpie/install/setup.bash

ros2 run graspnet_pkg graspnet_node --ros-args \
  -p "checkpoint_path:=$(ros2 pkg prefix graspnet_pkg)/share/graspnet_pkg/checkpoint-kn.tar" \
  -p enable_o3d_vis:=true \
  -p o3d_topk:=10 \
  -p camera_frame:=camera_base
```

期望输出：
```
Loaded checkpoint .../checkpoint-kn.tar (epoch: 18)
Open3D visualization window started
graspnet_node started. device=cuda:0, checkpoint=checkpoint-kn.tar, o3d_vis=True
Camera intrinsics: fx=910.5 fy=910.2 cx=959.2 cy=547.7 frame=rgb_camera_link
Publishing /graspnet/grasps (frame_id=base_link, grasps=10)
```

Open3D 窗口弹出：彩色点云 + Top1 红色夹爪 + 其余绿色夹爪。

---

## 验证

```bash
# 查看抓取话题
ros2 topic echo /graspnet/grasps --once

# 按需检测
ros2 service call /graspnet/detect magpie_interfaces/srv/DetectGrasps

# 确认 TF 树有 base_link → camera_base
ros2 run tf2_tools view_frames

# 确认输出帧 ID
ros2 topic echo /graspnet/grasps --once | grep frame_id
```

---

## 数据流

```
Kinect → /camera/color/image_raw (bgra8)
       → /camera/depth/image_raw (32FC1)
       → /camera/depth/camera_info
           │ ApproximateTimeSynchronizer
           ▼
GraspNet → 相机系 (R,t)
           │ TF: base_link ← camera_base (calibration_visualizer)
           ▼
/graspnet/grasps → GraspCandidateArray (base_link 系)
Open3D 窗口     → 点云 + 夹爪框 (相机系)
```

---

## 常见问题

**Q: `Image conversion failed: [16UC1] is not a color format`**
A: 两条都要做：1) 停掉旧 Kinect 进程重启 2) 加 `-p depth_unit:=32FC1`。

**Q: `Unexpected color encoding: '16UC1'`**
A: 同上，Kinect 没加 `depth_unit:=32FC1`，彩色图编码异常。

**Q: `TF transform failed: camera_base -> base_link`**
A: 终端 2 标定未启动或 camera_frame 参数不一致。

**Q: 位姿朝向不对**
A: 确认标定用的是 `_cambase.json`（非 `_ur.json`）。

**Q: Open3D 窗口不出现**
A: 确认 `enable_o3d_vis:=true`，SSH 需要 X11 forward（`ssh -X`）。

**Q: `Too few valid workspace points`**
A: 调整 `roi_*` 或 `depth_min/max`。
