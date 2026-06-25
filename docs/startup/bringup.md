# 启动指南 (Topic 驱动架构)

> 架构版本：v2 — 纯 Topic 驱动，无 ROS Action。
> 详细架构设计见 [global_planner 设计文档](../design/new_planner_design.md)。

## 一键启动（全流程）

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

**启动后自动行为**：global_planner 自动执行 gohome（moveL 到复位位姿 + 打开夹爪），进入 `IDLE` 等待任务。

## 任务调试

```bash
ros2 service call /vlm/task_command magpie_interfaces/srv/VlmCommand \
  "{command: '请帮我把纸巾盒放到篮子里'}"
```

VLM 返回 JSON → 自动发布到 `/executor/task_json` → global_planner 接管。fire-and-forget，不阻塞 `/vlm/task_command`。

## 启动参数

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `robot_ip` | `192.168.10.174` | UR5 控制柜 IP |
| `gripper_port` | `/dev/ttyUSB0` | Robotiq 2F-140 串口 |
| `speed` | `0.50` | moveL 线速度 (m/s)，建议首测用 0.1 |
| `acceleration` | `1.2` | moveL 加速度 (m/s²) |
| `timeout_sec` | `30.0` | 单次 moveTo 超时 (s) |

各功能包业务参数见各自 `config/<name>.yaml`，本 launch 不覆写。

## bringup 启动了什么

`full_pipeline_ur5.launch.py` 依次启动以下 11 个节点:

```
Camera → 标定 → VLM → Tracking → 位姿 → Kalman → Marker → GlobalPlanner → RTDE → 夹爪 → 工作空间可视化
```

| # | 节点名 | 包 | 作用 |
|---|--------|-----|------|
| 0 | `k4a_ros_device_node` | `azure_kinect_ros_driver` | RGB-D 相机驱动 (1080P, 30FPS) |
| 1 | `calibration_visualizer` | `object_pose_pkg` | 相机外参标定可视化 (TF: camera_base→base_link) |
| 2 | `vlm_robot_node` | `vlm_engine_pkg` | VLM 推理，发布 `/executor/task_json` |
| 3 | `local_tracking_node` | `tracking_pkg` | CSRT 多目标跟踪 |
| 4 | `object_pose_node` | `object_pose_pkg` | 2D bbox + 深度 → base_link 下 3D 位姿 |
| 5 | `kalman_predictor_node` | `kalman_predictor` | 12 态 EKF 预测，`/object_pose/predicted` |
| 6 | `object_pose_marker_node` | `object_pose_pkg` | RViz 3D 标记可视化 |
| 7 | `global_planner_node` | `global_planner_pkg` | **核心** 状态机 + Topic 下发 (取代 action_executor) |
| 8 | `ur_rtde_controller_node` | `ur_rtde_control_pkg` | UR5 RTDE 控制 (servoL/moveL)，TF，joint_states |
| 9 | `robotiq_2f140_node` | `gripper_pkg` | Robotiq 2F-140 夹爪 (激活后自动 release) |
| 10 | `workspace_visualizer` | `ur_rtde_control_pkg` | RViz 工作空间边界可视化 |

> 另提供 `tracking_test_ur5.launch.py`：将 global_planner 替换为 tracking_test_node，用于连续跟踪调试。

## 逐节点启动（调试用）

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
  -p calibration_json:="$(ros2 pkg prefix object_pose_pkg)/share/object_pose_pkg/json/2026-06-09_22-18-43_calibration_cambase.json" \
  -p camera_frame:=camera_base
```

### 2. VLM 引擎

```bash
ros2 run vlm_engine_pkg vlm_engine --ros-args -r __ns:=/
```

验证:
```bash
ros2 service call /vlm/task_command magpie_interfaces/srv/VlmCommand "{command: 'test'}"
ros2 service call /vlm/task_command magpie_interfaces/srv/VlmCommand \
  "{command: '画面中有什么物体'}"
```

### 3. Tracking

```bash
ros2 run tracking_pkg local_tracking_node --ros-args -r __ns:=/
```

### 4. 物体位姿

```bash
ros2 run object_pose_pkg object_pose_node --ros-args \
  -p calibration_json:="$(ros2 pkg prefix object_pose_pkg)/share/object_pose_pkg/json/2026-06-09_22-18-43_calibration_cambase.json" \
  -p camera_frame:=camera_base
```

验证:
```bash
ros2 topic echo /object_pose/target
```

### 5. Kalman 预测器

```bash
ros2 run kalman_predictor kalman_predictor_node --ros-args -r __ns:=/
```

### 6. RViz Marker

```bash
ros2 run object_pose_pkg object_pose_marker_node --ros-args \
  -p topic:=/object_pose/predicted
```

### 7. 全局执行器

```bash
ros2 launch global_planner_pkg global_planner.launch.py
```

或参数覆盖:

```bash
ros2 run global_planner_pkg global_planner_node --ros-args \
  -p grasp_circle_radius:=0.15 \
  -p z_safety_height:=0.30 \
  -p arm_cmd_rate:=50.0
```

验证:
```bash
ros2 topic echo /executor/state     # 应显示: GOHOME → IDLE
ros2 topic echo /arm_cmd            # GOHOME 期间持续下发，IDLE 后停止
```

### 8. UR5 RTDE 控制器

```bash
ros2 run ur_rtde_control_pkg ur_rtde_controller_node --ros-args \
  -p robot_ip:=192.168.10.174 \
  -p speed:=0.25 \
  -p acceleration:=0.5 \
  -p servol_lookahead_time:=0.08 \
  -p servol_gain:=300.0
```

验证:
```bash
ros2 topic echo /ur_rtde_controller/tcp_pose
ros2 run tf2_tools view_frames

# 手动 goto 测试
ros2 topic pub --once /arm_cmd magpie_interfaces/msg/ArmCmd \
  "{target_pose: {header: {frame_id: 'base_link'}, pose: {position: {x: 0.3, y: 0.0, z: 0.5}, orientation: {w: 1.0}}}, mode: 'goto'}"

# 手动 servoL 跟踪测试 (50Hz)
ros2 topic pub --rate 50 /arm_cmd magpie_interfaces/msg/ArmCmd \
  "{target_pose: {header: {frame_id: 'base_link'}, pose: {position: {x: 0.4, y: 0.1, z: 0.3}, orientation: {w: 1.0}}}, mode: 'track'}"
```

### 9. Robotiq 夹爪

```bash
ros2 run gripper_pkg robotiq_2f140_node --ros-args \
  -p serial_port:=/dev/ttyUSB0 \
  -p baudrate:=115200 \
  -p slave_address:=9 \
  -p speed:=128 \
  -p force:=128
```

新版本激活后自动 release 打开夹爪。

验证:
```bash
ros2 topic pub /gripper std_msgs/msg/Bool "{data: true}" --once   # 闭合
ros2 topic pub /gripper std_msgs/msg/Bool "{data: false}" --once  # 张开
```

## 启动后验证

```bash
# 1. 节点数检查（应 >= 11）
ros2 node list | wc -l

# 2. 相机图像到达
ros2 topic hz /camera/color/image_raw

# 3. TF 树完整
ros2 run tf2_tools view_frames
# 确认: camera_base → base_link → right_arm_flange_link

# 4. 新架构 Topic 在线
ros2 topic list | grep -E "executor|arm_cmd"
# 应包含: /executor/task_json, /executor/state, /arm_cmd

# 5. 状态机
ros2 topic echo /executor/state --once
# 应显示: IDLE

# 6. VLM 服务可用
ros2 service call /vlm/task_command magpie_interfaces/srv/VlmCommand \
  "{command: '画面中有什么物体'}"

# 7. 夹爪通信正常
ros2 topic pub /gripper std_msgs/msg/Bool "{data: false}" --once
```

## 常见启动问题

| 现象 | 原因 | 解决 |
|------|------|------|
| 相机只发 `/camera/device_status` | 驱动未 source | `source ~/Azure_Kinect_ROS_Driver/install/setup.bash` |
| `catkin_pkg` 模块未找到 | pip 包缺 | `pip install catkin_pkg empy` |
| 节点互相发现不了 | DOMAIN ID 不一致 | `echo $ROS_DOMAIN_ID`，所有终端统一 |
| UR5 连不上 | IP/RTDE 未开 | `ping <robot_ip>`，Polyscope 中启用 External Control |
| 状态机卡在 GOHOME | gohome 位姿不正确或 UR5 未连接 | 检查 `/ur_rtde_controller/tcp_pose` |
| servoL 报错 | RTDE 断连 | ping 确认连接；确认 ExternalControl 在运行 |
| 物体丢失进 GOHOME | 位姿超时 | 检查 `/object_pose/predicted`；增大 `pose_timeout_sec` |
| VLM 发命令无反应 | Topic 名不匹配 | `ros2 topic echo /executor/task_json` 确认消息到达 |
| servoL 抖动 | gain 太高或 lookahead 太短 | 降 `servol_gain` 到 200，升 lookahead 到 0.12 |
| 夹爪无响应 | 串口权限 | `sudo chmod 666 /dev/ttyUSB0` 或加 udev 规则 |
| `object_pose_node` 无输出 | 深度编码非 32FC1 | `ros2 topic echo /camera/depth/image_raw --once \| grep encoding` |
