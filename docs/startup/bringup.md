# 启动指南 (FoundationPose 6D 架构)

> 架构版本：v3 — FoundationPose 6D + Cutie 2D 跟踪 + 双源 Kalman 融合。
> 最后更新: 2026-07-10 — 移除 SSH 隧道，改用直连方式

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

Magpie 本机通过局域网直连 GPU 服务器 `192.168.10.242`，不需要 SSH 隧道。如果端口被防火墙拦截，需要放行 5555/9003/18081/18083 端口。

### VLM (可选)

如果不用 DashScope 云端而用本地 vLLM:

```bash
# GPU 服务器上已运行 qwen3-vl-30b :12067
# 或配置 vlm_engine.yaml 使用 DashScope/Zhipu API

---

## 方案 A: 一键启动 (推荐)

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash

ros2 launch magpie_bringup full_pipeline_ur5.launch.py \
  robot_ip:=192.168.10.174
```

启动后等待约 10 秒，日志出现 `[global_planner_node]: GOHOME → IDLE` 表示就绪。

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
| 0 | `k4a_bridge` | `k4a_ros2_bridge` | RGB-D 相机 (C++, 1080P 30fps) |
| 1 | `calibration_visualizer` | `object_pose_pkg` | TF 标定: base_link→rgb_camera_link |
| 2 | `vlm_robot_node` | `vlm_engine_pkg` | VLM 物体检测 + `/foundation_pose/init` |
| 3 | **`foundation_pose_coordinator`** | `foundationpose_pkg` | 首帧协调 + 跟踪循环 |
| 4 | **`kalman_predictor_node`** | `kalman_predictor` | 15D 双源 (FP 6D + Cutie 3D) |
| 5 | `object_pose_marker_node` | `object_pose_pkg` | RViz 可视化 |
| 6 | `global_planner_node` | `global_planner_pkg` | 6D 抓取规划 |
| 7 | `ur_rtde_controller_node` | `ur_rtde_control_pkg` | UR5 控制 |
| 8 | `robotiq_2f140_node` | `gripper_pkg` | 夹爪 |
| 9 | `workspace_visualizer` | `ur_rtde_control_pkg` | 工作空间可视化 |

**退役的节点**: `local_tracking_node` (OSTrack), `object_pose_node` (深度投影)

---

## 方案 B: 旧版 3-DoF 管道 (兼容/回退)

```bash
source /opt/ros/humble/setup.bash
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

Launch 文件自动启动 `k4a_ros2_bridge` (C++)，无需手动操作。

验证:
```bash
ros2 topic hz /camera/color/image_raw
ros2 topic hz /camera/depth/image_raw
```

### 1. 标定可视化

```bash
ros2 run object_pose_pkg calibration_visualizer --ros-args \
  --params-file "$(ros2 pkg prefix object_pose_pkg)/share/object_pose_pkg/config/object_pose.yaml" \
  -p calibration_json:="$(ros2 pkg prefix object_pose_pkg)/share/object_pose_pkg/json/2026-07-05_20-26-24_calibration.json" \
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
PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True ros2 run foundationpose_pkg foundation_pose_coordinator --ros-args \
  -p samhq_url:="http://192.168.10.242:9003" \
  -p fp_address:="tcp://192.168.10.242:5555" \
  -p hunyuan3d_url:="http://192.168.10.242:18081" \
  -p camera_frame:=rgb_camera_link \
  -p cutie_max_internal_size:=480 \
  -p fp_register_timeout_ms:=300000 \
  -p gravity_snap:=true
```

| 关键新参数 | 默认 | 说明 |
|-----------|------|------|
| `fp_register_timeout_ms` | `60000` | **注册超时 (ms)**，首次 init 含 Hunyuan3D 生成需设 300000 |
| `gravity_snap` | `true` | **重力修正**: 将最近垂直的 mesh 轴 Snap 到世界 Z 轴，修正无纹理物体 scorer 误导的倾角 |
| `gravity_snap_threshold_deg` | `30.0` | Snap 触发的最大偏离角 (度)，超过则不修正 |
| `cutie_max_internal_size` | `480` | Cutie 内部分辨率，`-1` 用原生 (需 VRAM > 24G) |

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
  "{object_names: [], bboxes_xywh: []}" 
# 注: 正常由 VLM 触发，手动调仅为连通性验证

# 2. 相机帧到达
ros2 topic hz /camera/color/image_raw

# 3. Coordinator 就绪
ros2 topic echo /object_pose/cutie_pos --once   # 需要先有跟踪目标
ros2 topic echo /object_pose/target --once

# 4. Cutie mask 轮廓 (debug)
ros2 run rqt_image_view rqt_image_view /foundation_pose/debug_mask

# 5. FP 3D bbox 投影到画面 (debug) — 新版
ros2 run rqt_image_view rqt_image_view /foundation_pose/debug_fp_bbox
# 或: ros2 run image_view image_view image:=/foundation_pose/debug_fp_bbox

# 6. Kalman 预测输出 (等待 init 完成后才有)
ros2 topic echo /object_pose/predicted --once

# 7. Planner 状态
ros2 topic echo /executor/state --once
# 应显示: IDLE

# 8. VLM 可用
ros2 service call /vlm/task_command magpie_interfaces/srv/VlmCommand \
  "{command: '画面中有什么物体'}"
```

---

## 关键参数调优

| 参数 | 默认 | 说明 |
|------|------|------|
| `fp_interval` | `0.2` | FP track_one 调用间隔 (s) = 5Hz |
| `fp_register_timeout_ms` | `60000` | **注册超时 (ms)**，首次 init 含 Hunyuan3D 建议 300000 |
| `hunyuan3d_timeout` | `180` | 首次 mesh 生成超时 (s) |
| `gravity_snap` | `true` | 重力修正: 修正无纹理物体的倾角 |
| `gravity_snap_threshold_deg` | `30.0` | Snap 触发最大偏离角 (度) |
| `gripper_width` | `0.14` | Robotiq 2F-140 最大开口 (m) |
| `local_approach_z` | `0.28` | 悬停高度 (m) |
| `grip_depth` | `0.08` | 下探深度 (m) |
| `r_cutie_z` | `0.03` | Cutie Z 噪声 (m) — 深度不准时加大 |
| `q_offset` | `1e-6` | 传感器偏差学习率 — 越小越坚持旧值 |

## 常见问题

| 现象 | 原因 | 解决 |
|------|------|------|
| `/foundation_pose/init` 无服务 | coordinator 未启动 | 确认 coordinator 节点运行 |
| init 超时 / "ZMQ recv timeout" | FP register 耗时 > `fp_register_timeout_ms` | 加大 `-p fp_register_timeout_ms:=300000` |
| init 超时 (Hunyuan3D) | Hunyuan3D 未启动 | `bash deploy_hunyuan3d.sh start` |
| 物体倾角偏大 (如 22°) | 无纹理物体 scorer 区分度不足 | 开启 `gravity_snap:=true`；或服务端降低 `register_iterations` |
| 物体纹理/颜色不对 | 旧版 OBJ 传输丢失纹理 | 已修复为 GLB 格式，清缓存重试 |
| cutie_engine 加载失败 | 权重未下载 | 下载至 `models/cutie/` |
| Kalman 无输出 | 话题名/坐标系不匹配 | 检查 `camera_frame` 参数 |
| 状态机卡在 GOHOME | UR5 未连接或 gohome 位姿不对 | 检查 robot_ip 和 tcp_pose |
| debug_fp_bbox 无画面 | 无 active session | 先 VLM 触发 init 创建 session |
