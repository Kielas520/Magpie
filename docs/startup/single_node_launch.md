# 逐层单节点启动指南

> 按数据链路分层，每层独立 launch 启动。所有命令已实测验证（2026-06-07）。

## 前置条件

```bash
source /opt/ros/humble/setup.bash
source ~/Azure_Kinect_ROS_Driver/install/setup.bash   # 相机驱动，可选
source install/setup.bash
```

---

## 数据链路总览

```
Layer 0 (硬件采集)
  ├─ Kinect 相机 (azure_kinect_ros_driver)
  └─ 标定可视化 (object_pose_pkg / calibration_visualizer)

  ↓ /camera/color/image_raw, /camera/depth/image_raw, /camera/color/camera_info

Layer 1 (感知链路)
  ├─ VLM 推理 (vlm_engine_pkg)          → /vlm/task_command (srv)
  ├─ 2D 跟踪 (tracking_pkg)             → /tracking/start, /tracking/result
  ├─ 2D→3D 位姿 (object_pose_pkg)      → /object_pose/target
  └─ Kalman 预测 (kalman_predictor)     → /object_pose/predicted

  ↓ /object_pose/predicted (PoseStamped)

Layer 2 (可视化)
  └─ RViz Marker (object_pose_pkg / marker_node) → /object_pose/predicted_markers

Layer 3 (任务执行)
  └─ 全局执行器 (global_planner_pkg)    → /executor/task_json (Topic)
                                           → /arm_cmd (Topic, goto/track)

Layer 4 (硬件控制)
  ├─ UR5 RTDE (ur_rtde_control_pkg)     → TF: base_link→right_arm_flange_link
  └─ 夹爪 (gripper_pkg)                 → /gripper (std_msgs/Bool)
```

---

## Layer 0 — 硬件采集

### Kinect 相机

注意：`azure_kinect_ros_driver` 无独立 launch 文件，需 `ros2 run`：

```bash
source ~/Azure_Kinect_ROS_Driver/install/setup.bash

ros2 run azure_kinect_ros_driver node --ros-args \
  -p depth_enabled:=true -p depth_unit:='16UC1' -p depth_mode:='NFOV_UNBINNED' \
  -p color_enabled:=true -p color_format:='bgra' -p color_resolution:='1080P' \
  -p fps:=30 -p point_cloud:=false -p rgb_point_cloud:=false \
  -r rgb/image_raw:=/camera/color/image_raw \
  -r rgb/camera_info:=/camera/color/camera_info \
  -r depth_to_rgb/image_raw:=/camera/depth/image_raw \
  -r depth_to_rgb/camera_info:=/camera/depth/camera_info
```

验证：

```bash
ros2 topic hz /camera/color/image_raw   # 预期 ~30 Hz
ros2 topic hz /camera/depth/image_raw   # 预期 ~30 Hz
ros2 topic echo /camera/depth/image_raw --once | grep encoding  # 确认是 32FC1 -> 16UC1
```

常见问题：

| 现象 | 原因 | 解决 |
|------|------|------|
| `k4a_capture_t (nil)` 刷屏 | 相机未连接或 USB 带宽不足 | 检查 USB 线 / 重新插拔 / 换 USB 3.0 口 |
| `depth_unit` 显示 `16UC1` 而非 `32FC1` | ROS2 参数传递格式问题 | 务必用 `depth_unit:='16UC1'`（单引号包裹） |
| 只发 `/camera/device_status` | 驱动未 source | `source ~/Azure_Kinect_ROS_Driver/install/setup.bash` |

### 标定可视化

**必须手动设置 `calibration_json`**：YAML 中该值为空字符串，独立启动时标定可视化器会 warning 并跳过。需在命令行覆盖或修改 YAML：

```bash
# 方式 1：ros2 run 直接覆盖参数
ros2 run object_pose_pkg calibration_visualizer --ros-args \
  -p calibration_json:="$(ros2 pkg prefix object_pose_pkg)/share/object_pose_pkg/json/2026-06-06_21-18-06_calibration_cambase.json" \
  -p camera_frame:=camera_base

# 方式 2：修改 object_pose.yaml 中 /calibration_visualizer 段的 calibration_json 值
```

---

## Layer 1 — 感知链路

### VLM 推理引擎

```bash
ros2 launch vlm_engine_pkg vlm_engine.launch.py
```

验证：

```bash
ros2 service call /vlm/task_command magpie_interfaces/srv/VlmCommand \
  "{command: '画面中有什么物体'}"
```

### 2D 多目标跟踪

```bash
ros2 launch tracking_pkg local_tracking.launch.py
```

验证：

```bash
ros2 service call /tracking/start magpie_interfaces/srv/StartTracking \
  "{object_names: ['test'], bboxes: [100.0, 100.0, 200.0, 200.0]}"
ros2 topic echo /tracking/result
```

### 2D Bbox + 深度 → 3D 位姿

```bash
ros2 launch object_pose_pkg object_pose.launch.py
```

注意：此 launch 同时启动 `calibration_visualizer`、`object_pose_node`、`object_pose_marker_node` 三个节点。它们的 `calibration_json` 均来自 YAML，独立启动时需覆盖：

```bash
# 如果已在 Layer 0 启动了标定可视化，单独起位姿节点：
ros2 run object_pose_pkg object_pose_node --ros-args \
  -p calibration_json:="$(ros2 pkg prefix object_pose_pkg)/share/object_pose_pkg/json/<your_calib>.json" \
  -p camera_frame:=camera_base
```

验证：

```bash
ros2 topic echo /object_pose/target
```

### Kalman 12 态 EKF 预测

```bash
ros2 launch kalman_predictor kalman_predictor.launch.py
```

验证：

```bash
ros2 topic echo /object_pose/predicted
```

---

## Layer 2 — 可视化

### RViz 3D Marker

```bash
ros2 run object_pose_pkg object_pose_marker_node --ros-args \
  -p topic:=/object_pose/predicted
```

参数：

| 参数 | 默认 | 说明 |
|------|------|------|
| `topic` | `/object_pose/predicted` | 订阅哪个位姿话题（可选 `/object_pose/target`） |
| `fallback_topic` | `/object_pose/target` | 主话题无数据时的回退 |
| `frame_id` | `base_link` | Marker 参考坐标系 |
| `marker_scale` | `0.04` | 球体半径 (m) |

---

## Layer 3 — 任务执行

### 全局执行器 (global_planner)

```bash
ros2 launch global_planner_pkg global_planner.launch.py
```

关键参数（默认从 YAML 读取，也可 `ros2 run` 覆盖）：

```bash
ros2 run global_planner_pkg global_planner_node --ros-args \
  -p grasp_circle_radius:=0.10 \
  -p z_safety_height:=0.35 \
  -p arm_cmd_rate:=50.0
```

验证：

```bash
ros2 topic echo /executor/state     # 应显示: GOHOME → IDLE
ros2 topic echo /arm_cmd            # GOHOME 期间持续下发，IDLE 后停止
```

---

## Layer 4 — 硬件控制

### UR5 RTDE 控制器

默认从 YAML 读取配置（`config/ur_rtde_controller.yaml`）。需覆盖时用 `ros2 run`：

```bash
# 用法 1：使用 YAML 默认值（robot_ip=192.168.10.174, speed=0.50）
ros2 launch ur_rtde_control_pkg ur_rtde_controller.launch.py

# 用法 2：ros2 run 覆盖参数（调试推荐）
ros2 run ur_rtde_control_pkg ur_rtde_controller_node --ros-args \
  -p robot_ip:=192.168.10.174 \
  -p speed:=0.25 \
  -p acceleration:=0.5 \
  -p timeout_sec:=30.0
```

参数：

| 参数 | 默认 | 说明 |
|------|------|------|
| `robot_ip` | `192.168.10.174` | UR5 控制柜 IP |
| `speed` | `0.50` | moveL 线速度 (m/s)，调试建议 0.1~0.25 |
| `acceleration` | `1.2` | moveL 加速度 (m/s²) |
| `timeout_sec` | `30.0` | 单次运动超时 (s) |
| `frame_id` | `base_link` | TF 父帧 |

验证：

```bash
ros2 topic list | grep arm_cmd
ros2 run tf2_tools view_frames  # 确认 base_link → right_arm_flange_link 链存在
```

### Robotiq 2F-140 夹爪

```bash
ros2 launch gripper_pkg gripper.launch.py
```

需覆盖参数时：

```bash
ros2 run gripper_pkg robotiq_2f140_node --ros-args \
  -p serial_port:=/dev/ttyUSB0 \
  -p baudrate:=115200 \
  -p slave_address:=9 \
  -p speed:=128 \
  -p force:=128
```

验证：

```bash
ros2 topic pub /gripper std_msgs/msg/Bool "{data: true}" --once   # 闭合
ros2 topic pub /gripper std_msgs/msg/Bool "{data: false}" --once  # 张开
```

常见问题：

| 现象 | 解决 |
|------|------|
| 串口无权限 | `sudo chmod 666 /dev/ttyUSB0` 或添加 udev 规则 |
| 激活超时（首次上电需 ~5s 自标定，当前硬编码 1s） | 重启节点重试 |

---

## Layer 5 — 可选扩展

### 语音命令

```bash
ros2 launch voice_command_pkg voice_command.launch.py
```

> **状态：桩**。`get_command_text_from_voice()` 直接 `raise NotImplementedError`，ASR 逻辑待实现。

### FoundationPose 6-DoF 跟踪

```bash
ros2 launch foundationpose_pkg foundation_pose.launch.py \
  zmq_server:=tcp://127.0.0.1:5555 \
  text_prompt:="red mug"
```

> **状态：设计阶段**。ZMQ 协议（REQ/REP）与实际服务器（PUSH/PULL + PUB/SUB）不匹配。mesh 文件未提供。详见 `docs/architecture/trouble/package_audit_all.md`。

---

## 各包 Launch 文件与 YAML 配置对应表

| 包 | Launch | YAML | 节点数 | Launch 可覆盖参数？ |
|----|--------|------|--------|-------------------|
| `object_pose_pkg` | `object_pose.launch.py` | `config/object_pose.yaml` | 3 | 否（仅 `params_file` 一个参数） |
| `vlm_engine_pkg` | `vlm_engine.launch.py` | `config/vlm_engine.yaml` | 1 | 否（同上） |
| `tracking_pkg` | `local_tracking.launch.py` | `config/tracking.yaml` | 1 | 否（同上） |
| `kalman_predictor` | `kalman_predictor.launch.py` | `config/kalman_predictor.yaml` | 1 | 否（同上） |
| `global_planner_pkg` | `global_planner.launch.py` | `config/global_planner.yaml` | 1 | 否（同上） |
| `ur_rtde_control_pkg` | `ur_rtde_controller.launch.py` | `config/ur_rtde_controller.yaml` | 1 | 否（同上） |
| `gripper_pkg` | `gripper.launch.py` | `config/robotiq_2f140.yaml` | 1 | 否（同上） |
| `voice_command_pkg` | `voice_command.launch.py` | `config/voice_command.yaml` | 1 | 否（同上） |
| `foundationpose_pkg` | `foundation_pose.launch.py` | 无 YAML（参数内联在 launch 中） | 1 | 是 |
| `magpie_bringup` | `full_pipeline_ur5.launch.py` | 各包 YAML | 10 | 部分（robot_ip, gripper_port, speed, acceleration, timeout_sec） |

> **重要**：除 `foundationpose_pkg` 外，所有包的独立 launch 文件只暴露 `params_file` 一个参数，不暴露业务参数（如 `robot_ip`、`speed` 等）。**需要覆盖业务参数时用 `ros2 run` + `--ros-args`，不要对 launch 加 CLI 参数**。

---

## 分场景启动组合

### 场景 A：纯感知调试（不含机械臂和夹爪）

```bash
# Layer 0 — 需确保 Kinect 已启动
# Layer 1
ros2 launch vlm_engine_pkg vlm_engine.launch.py &
ros2 launch tracking_pkg local_tracking.launch.py &
ros2 launch kalman_predictor kalman_predictor.launch.py &
# 位姿节点需指定标定文件
ros2 run object_pose_pkg object_pose_node --ros-args \
  -p calibration_json:="/path/to/calib.json" \
  -p camera_frame:=camera_base &
```

### 场景 B：感知 + 执行（完整联调）

```bash
# Layer 0 — Kinect + 标定（需确保相机已插）
ros2 run object_pose_pkg calibration_visualizer --ros-args \
  -p calibration_json:="/path/to/calib.json" -p camera_frame:=camera_base &
sleep 2

# Layer 1
ros2 launch vlm_engine_pkg vlm_engine.launch.py &
ros2 launch tracking_pkg local_tracking.launch.py &
ros2 launch kalman_predictor kalman_predictor.launch.py &
ros2 run object_pose_pkg object_pose_node --ros-args \
  -p calibration_json:="/path/to/calib.json" -p camera_frame:=camera_base &
sleep 3

# Layer 2（可选）
ros2 run object_pose_pkg object_pose_marker_node --ros-args -p topic:=/object_pose/predicted &

# Layer 3
ros2 launch global_planner_pkg global_planner.launch.py &
sleep 2

# Layer 4
ros2 run ur_rtde_control_pkg ur_rtde_controller_node --ros-args \
  -p robot_ip:=192.168.10.174 -p speed:=0.25 -p acceleration:=0.5 &
ros2 run gripper_pkg robotiq_2f140_node --ros-args \
  -p serial_port:=/dev/ttyUSB0 &
wait
```

### 场景 C：仅运动控制调试（不含感知）

```bash
# Layer 3
ros2 launch global_planner_pkg global_planner.launch.py &
sleep 2

# Layer 4
ros2 run ur_rtde_control_pkg ur_rtde_controller_node --ros-args \
  -p robot_ip:=192.168.10.174 -p speed:=0.1 -p acceleration:=0.3 &
ros2 run gripper_pkg robotiq_2f140_node --ros-args \
  -p serial_port:=/dev/ttyUSB0 &
```

---

## 逐层验证检查点

```bash
# Layer 0：相机是否在发图
ros2 topic hz /camera/color/image_raw
ros2 topic hz /camera/depth/image_raw
ros2 topic echo /camera/depth/image_raw --once | grep encoding

# Layer 1：感知链路
ros2 service call /vlm/task_command magpie_interfaces/srv/VlmCommand "{command: 'test'}"
ros2 topic echo /tracking/result --once
ros2 topic echo /object_pose/target --once
ros2 topic echo /object_pose/predicted --once

# Layer 3：Action 在线
ros2 action list
# 应有: /execute_pose, /action_executor/execute

# Layer 4：TF 树完整
ros2 run tf2_tools view_frames
# 应有: base_link → right_arm_flange_link

# Layer 4：夹爪通信
ros2 topic pub /gripper std_msgs/msg/Bool "{data: false}" --once
# 夹爪应张开（无报错即通信正常）
```
