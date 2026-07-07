# 启动指南 (FoundationPose 6D 架构)

> 架构版本：v3 — FoundationPose 6D + Cutie 2D 跟踪 + 双源 Kalman 融合。

---

## 前置: 远程服务启动

在 GPU 服务器 `192.168.10.242` 上依次启动：

```bash
# 1. FoundationPose ZMQ (port 5555)
bash /home/tsingtech/magpie_srv/scripts/deploy_foundation_pose.sh start

# 2. SAM-HQ HTTP (port 9003)
bash /home/tsingtech/magpie_srv/scripts/deploy_sam_hq.sh start

# 3. Hunyuan3D Internal (port 18083, conda:hunyuan3d)
bash /data1/bodyai2/Hunyuan3D-2.1/deploy_api.sh start

# 4. Hunyuan3D Wrapper (port 18081, conda:magpie_srv)
bash /home/tsingtech/magpie_srv/scripts/deploy_hunyuan3d.sh start

# 验证
bash /home/tsingtech/magpie_srv/scripts/deploy_foundation_pose.sh test
bash /home/tsingtech/magpie_srv/scripts/deploy_sam_hq.sh test
bash /home/tsingtech/magpie_srv/scripts/deploy_hunyuan3d.sh test
```

### SSH 隧道 (防火墙绕过)

如果 Magpie 本机到 GPU 服务器的 HTTP 端口被防火墙拦截 (nmap 显示 `filtered`)，在 Magpie 本机开隧道：

```bash
# SAM-HQ (9003 → 本地 9004, 9003 可能被 VSCode 占用)
ssh -fNL 9004:127.0.0.1:9003 bodyai2@192.168.10.242 -p 48097

# Hunyuan3D Wrapper
ssh -fNL 18081:127.0.0.1:18081 bodyai2@192.168.10.242 -p 48097

# Hunyuan3D Internal (调试用)
ssh -fNL 18083:127.0.0.1:18083 bodyai2@192.168.10.242 -p 48097
```

验证隧道:
```bash
curl http://127.0.0.1:9004/health    # → {"status":"ok"}
curl http://127.0.0.1:18081/health   # → {"status":"healthy","backend":"healthy"}
```

启动时用 `localhost` 端口:
```bash
ros2 launch foundationpose_pkg foundation_pose.launch.py \
  fp_address:=tcp://192.168.10.242:5555 \
  samhq_url:=http://127.0.0.1:9004 \
  hunyuan3d_url:=http://127.0.0.1:18081 \
  camera_frame:=rgb_camera_link
```

### VLM (可选)

如果不用 DashScope 云端而用本地 vLLM:

```bash
# GPU 服务器上已运行 qwen3-vl-30b :12067
# 或配置 vlm_engine.yaml 使用 DashScope/Zhipu API
```

---

## 方案 A: FoundationPose 6D 全链路 (推荐)

### 一键启动

```bash
source /opt/ros/humble/setup.bash
source ~/Azure_Kinect_ROS_Driver/install/setup.bash
source install/setup.bash

ros2 launch foundationpose_pkg foundation_pose.launch.py \
  fp_address:=tcp://192.168.10.242:5555 \
  samhq_url:=http://192.168.10.242:9003 \
  hunyuan3d_url:=http://192.168.10.242:18081 \
  camera_frame:=rgb_camera_link
```

### 启动后行为

1. Coordinator 开始订阅相机帧
2. `/foundation_pose/init` 服务就绪
3. VLM 发出命令后自动走首帧管线 (SAM-HQ → Hunyuan3D mesh → FP register → Cutie init)
4. Kalman 开始双源融合 (FP 6D + Cutie 3D)
5. GlobalPlanner 收到预测位姿后执行抓取

### 手动触发任务

```bash
ros2 service call /vlm/task_command magpie_interfaces/srv/VlmCommand \
  "{command: '请帮我把杯子放到篮子里'}"
```

### FoundationPose 启动了什么

| # | 节点 | 包 | 作用 |
|---|------|-----|------|
| 0 | `k4a_ros_device_node` | `azure_kinect_ros_driver` | RGB-D 相机 (1080P 30fps) |
| 1 | `calibration_visualizer` | `object_pose_pkg` | TF 标定: camera_base→base_link |
| 2 | `vlm_robot_node` | `vlm_engine_pkg` | VLM 物体检测 + `/foundation_pose/init` |
| 3 | **`foundation_pose_coordinator`** | `foundationpose_pkg` | **新**: 首帧协调 + 跟踪循环 |
| 4 | **`kalman_predictor_node`** | `kalman_predictor` | **新**: 15D 双源 (FP 6D + Cutie 3D) |
| 5 | `object_pose_marker_node` | `object_pose_pkg` | RViz 可视化 |
| 6 | `global_planner_node` | `global_planner_pkg` | **已升级**: 6D 抓取规划 |
| 7 | `ur_rtde_controller_node` | `ur_rtde_control_pkg` | UR5 控制 |
| 8 | `robotiq_2f140_node` | `gripper_pkg` | 夹爪 |
| 9 | `workspace_visualizer` | `ur_rtde_control_pkg` | 工作空间可视化 |

**退役的节点**: `local_tracking_node` (OSTrack), `object_pose_node` (深度投影)

---

## 方案 B: 旧版 3-DoF 管道 (兼容/回退)

```bash
source /opt/ros/humble/setup.bash
source ~/Azure_Kinect_ROS_Driver/install/setup.bash
source install/setup.bash

ros2 launch magpie_bringup full_pipeline_ur5.launch.py \
  robot_ip:=192.168.10.174 \
  speed:=0.25 \
  acceleration:=0.5 \
  gripper_port:=/dev/ttyUSB0
```

使用 OSTrack + 深度投影 + Kalman3D。不需要远程 GPU 服务。

---

## 逐节点启动 (方案 A 调试用)

### 0. 相机

```bash
source ~/Azure_Kinect_ROS_Driver/install/setup.bash
ros2 run azure_kinect_ros_driver node --ros-args \
  -p depth_enabled:=true -p depth_unit:='32FC1' -p color_enabled:=true \
  -p color_format:='bgra' -p color_resolution:='1080P' -p fps:=30 \
  -p point_cloud:=false -p rgb_point_cloud:=false \
  -r rgb/image_raw:=/camera/color/image_raw \
  -r rgb/camera_info:=/camera/color/camera_info \
  -r depth_to_rgb/image_raw:=/camera/depth/image_raw \
  -r depth_to_rgb/camera_info:=/camera/depth/camera_info
```

验证:
```bash
ros2 topic hz /camera/color/image_raw
ros2 topic hz /camera/depth/image_raw
```

### 1. 标定可视化

```bash
ros2 run object_pose_pkg calibration_visualizer --ros-args \
  --params-file "$(ros2 pkg prefix object_pose_pkg)/share/object_pose_pkg/config/object_pose.yaml" \
  -p calibration_json:="$(ros2 pkg prefix object_pose_pkg)/share/object_pose_pkg/json/2026-07-05_20-26-24_calibration_cambase.json" \
  -p camera_frame:=rgb_camera_link
```

### 2. VLM

```bash
ros2 run vlm_engine_pkg vlm_engine --ros-args --params-file "$(ros2 pkg prefix vlm_engine_pkg)/share/vlm_engine_pkg/config/vlm_engine.yaml"
```

验证:
```bash
ros2 service call /vlm/task_command magpie_interfaces/srv/VlmCommand "{command: 'test'}"
```

### 3. FoundationPose Coordinator

```bash
ros2 run foundationpose_pkg foundation_pose_coordinator --ros-args \
  -p samhq_url:="http://192.168.10.242:9003" \
  -p fp_address:="tcp://192.168.10.242:5555" \
  -p hunyuan3d_url:="http://192.168.10.242:18081" \
  -p camera_frame:=rgb_camera_link
# 有 SSH 隧道时:
#   -p samhq_url:="http://127.0.0.1:9004" \
#   -p hunyuan3d_url:="http://127.0.0.1:18081"
```

### 4. Kalman

```bash
ros2 run kalman_predictor kalman_predictor_node --ros-args \
  --params-file "$(ros2 pkg prefix kalman_predictor)/share/kalman_predictor/config/kalman_predictor.yaml" \
  -p target_topic:="/object_pose/target" \
  -p cutie_pose_topic:="/object_pose/cutie_pos" \
  -p camera_frame:=rgb_camera_link
```

### 5. Marker

```bash
ros2 run object_pose_pkg object_pose_marker_node --ros-args \
  -p topic:=/object_pose/predicted
```

### 6. GlobalPlanner

```bash
ros2 run global_planner_pkg global_planner_node --ros-args \
  --params-file "$(ros2 pkg prefix global_planner_pkg)/share/global_planner_pkg/config/global_planner.yaml" \
  -p pose_topic:="/object_pose/predicted"
```

### 7. UR5

```bash
ros2 run ur_rtde_control_pkg ur_rtde_controller_node --ros-args \
  --params-file "$(ros2 pkg prefix ur_rtde_control_pkg)/share/ur_rtde_control_pkg/config/ur_rtde_controller.yaml" \
  -p robot_ip:=192.168.10.174 -p speed:=0.25 -p acceleration:=0.5
```

验证:
```bash
ros2 topic echo /ur_rtde_controller/tcp_pose
```

### 8. 夹爪

```bash
ros2 run gripper_pkg robotiq_2f140_node --ros-args \
  --params-file "$(ros2 pkg prefix gripper_pkg)/share/gripper_pkg/config/robotiq_2f140.yaml" \
  -p serial_port:=/dev/ttyUSB0
```

验证:
```bash
ros2 topic pub /gripper std_msgs/msg/Bool "{data: false}" --once  # 张开
```

### 9. 工作空间

```bash
ros2 run ur_rtde_control_pkg workspace_visualizer --ros-args \
  -p global_planner_yaml:="$(ros2 pkg prefix global_planner_pkg)/share/global_planner_pkg/config/global_planner.yaml"
```

---

## 启动后验证

```bash
# 1. Coordinator 服务在线
ros2 service call /foundation_pose/init magpie_interfaces/srv/InitFoundationPose \
  "{object_names: [], bboxes_xywh: [], mesh_paths: [], frame: {}}" 

# 2. 相机帧到达
ros2 topic hz /camera/color/image_raw

# 3. Coordinator 就绪
ros2 topic echo /object_pose/cutie_pos --once   # 需要先有跟踪目标
ros2 topic echo /object_pose/target --once

# 3. Cutie mask 轮廓 (debug)
ros2 run rqt_image_view rqt_image_view /foundation_pose/debug_mask

# 4. Kalman 预测输出 (等待 init 完成后才有)
ros2 topic echo /object_pose/predicted --once

# 5. Planner 状态
ros2 topic echo /executor/state --once
# 应显示: IDLE

# 6. VLM 可用
ros2 service call /vlm/task_command magpie_interfaces/srv/VlmCommand \
  "{command: '画面中有什么物体'}"
```

---

## 关键参数调优

| 参数 | 默认 | 说明 |
|------|------|------|
| `fp_interval` | `0.2` | FP track_one 调用间隔 (s) = 5Hz |
| `hunyuan3d_timeout` | `180` | 首次 mesh 生成超时 (s) |
| `gripper_width` | `0.14` | Robotiq 2F-140 最大开口 (m) |
| `local_approach_z` | `0.28` | 悬停高度 (m) |
| `grip_depth` | `0.08` | 下探深度 (m) |
| `r_cutie_z` | `0.03` | Cutie Z 噪声 (m) — 深度不准时加大 |
| `q_offset` | `1e-6` | 传感器偏差学习率 — 越小越坚持旧值 |

## 常见问题

| 现象 | 原因 | 解决 |
|------|------|------|
| `/foundation_pose/init` 无服务 | coordinator 未启动 | `ros2 run foundationpose_pkg foundation_pose_coordinator` |
| init 超时 | Hunyuan3D 未启动 | `bash deploy_hunyuan3d.sh start` |
| cutie_engine 加载失败 | 权重未下载 | 下载至 `models/cutie/` |
| Kalman 无输出 | 话题名/坐标系不匹配 | 检查 `camera_frame` 参数 |
| 状态机卡在 GOHOME | UR5 未连接或 gohome 位姿不对 | 检查 robot_ip 和 tcp_pose |
