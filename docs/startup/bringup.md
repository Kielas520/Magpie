# 启动指南

## 一键启动（全流程）

```bash
source /opt/ros/humble/setup.bash
source ~/Azure_Kinect_ROS_Driver/install/setup.bash
source ~/magpie_ws/install/setup.bash

ros2 launch magpie_bringup full_pipeline_ur5.launch.py \
  robot_ip:=192.168.10.174 \
  rtde_speed:=0.25 \
  rtde_accel:=0.5 \
  gripper_port:=/dev/ttyUSB0
```

## 任务调试
```bash
ros2 service call /vlm/task_command magpie_interfaces/srv/VlmCommand \
  "{command: '奶龙，请帮我把纸巾盒放到篮子里'}"
```

res
```bash
(kielas) tsingtech@tsingtech-Z590-UD:~/Magpie$ ros2 service call /vlm/task_command magpie_interfaces/srv/VlmCommand   "{command: '奶龙，请帮我把bottle放到篮子里'}"
requester: making request: magpie_interfaces.srv.VlmCommand_Request(command='奶龙，请帮我把bottle放到篮子里')

response:
magpie_interfaces.srv.VlmCommand_Response(success=True, result_json='{"say": "目标物体为bottle和篮子，需要将bottle放入篮子中", "task": "抓取bottle，放入篮子中", "acts": [["moveTo", "bottle"], ["grip", "bottle"], ["moveTo", "basket"], ["release"]], "objs": {"bottle": [424, 266, 567, 448], "basket": [593, 137, 824, 414]}}', message='')

```

## 启动参数

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `robot_ip` | `192.168.10.174` | UR5 控制柜 IP |
| `gripper_port` | `/dev/ttyUSB0` | Robotiq 2F-140 串口 |
| `rtde_speed` | `0.50` | moveL 线速度 (m/s)，建议首测用 0.1 |
| `rtde_accel` | `1.2` | moveL 加速度 (m/s²) |
| `rtde_timeout` | `30.0` | 单次 moveTo 超时 (s) |

`action_executor_node` 内部参数（写死在 launch 中）:

| 参数 | 值 | 说明 |
|------|-----|------|
| `move_to_z_offset` | `0.22` | 悬停时在物体上方的偏移量 (m) |
| `grip_z_clamp` | `0.24` | z 轴电子围栏最低限 (m) |
| `move_to_tracking_timeout_sec` | `20.0` | 视觉伺服全过程超时 (s) |
| `ee_down_orientation` | `(0,1,0,0)` | 末端朝下的固定姿态四元数 |

## bringup 启动了什么

`full_pipeline_ur5.launch.py` 依次启动以下 10 个节点:

```
Camera (Kinect) → 标定可视化 → VLM → Tracking → 位姿计算 → GraspNet → Kalman → 动作执行 → UR5 RTDE → 夹爪
```

| # | 节点名 | 包 | 可执行文件 | 作用 |
|---|--------|-----|-----------|------|
| 0 | `k4a_ros_device_node` | `azure_kinect_ros_driver` | `node` | RGB-D 相机驱动 (1080P, 30FPS, 32FC1 深度) |
| 1 | `calibration_visualizer` | `object_pose_pkg` | `calibration_visualizer` | 相机外参标定可视化 (TF: camera_base→base_link) |
| 2 | `vlm_robot_node` | `vlm_engine_pkg` | `vlm_engine` | VLM 推理引擎, 注册 `/vlm/task_command` 服务 |
| 3 | `local_tracking_node` | `tracking_pkg` | `local_tracking_node` | CSRT 多目标跟踪, 注册 `/tracking/start` / `/tracking/stop` |
| 4 | `object_pose_node` | `object_pose_pkg` | `object_pose_node` | 2D bbox + 深度图 → 3D 位姿, 发布 `/object_pose/target` |
| 5 | `graspnet_node` | `graspnet_pkg` | `graspnet_node` | GraspNet 抓取检测, `/detect_grasps` 服务, `/grasp_candidates` 话题 |
| 6 | `kalman_predictor_node` | `kalman_predictor` | `kalman_predictor_node` | 12 态 EKF 预测, 发布 `/object_pose/predicted` |
| 7 | `object_pose_marker_node` | `object_pose_pkg` | `object_pose_marker_node` | RViz 3D 标记可视化 |
| 8 | `action_executor_node` | `action_executor_pkg` | `action_executor_node` | 任务执行引擎, `/action_executor/execute` ActionServer |
| 9 | `ur_rtde_controller_node` | `ur_rtde_control_pkg` | `ur_rtde_controller_node` | UR5 RTDE 控制, `/execute_pose` ActionServer, TF 发布 |
| 10 | `robotiq_2f140_node` | `gripper_pkg` | `robotiq_2f140_node` | Robotiq 2F-140 夹爪 Modbus RTU 控制 |

## 逐节点启动（调试用）

如果需要单独启动某个节点进行调试，按以下顺序：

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
  -p calibration_json:="$(ros2 pkg prefix object_pose_pkg)/share/object_pose_pkg/json/2026-06-03_22-33-07_calibration_cambase.json" \
  -p camera_frame:=camera_base
```

### 2. VLM 引擎

```bash
ros2 run vlm_engine_pkg vlm_engine --ros-args -r __ns:=/
```

验证:
```bash
ros2 service call /vlm/task_command magpie_interfaces/srv/VlmCommand "{command: 'test'}"
```# 5. VLM 服务可用
ros2 service call /vlm/task_command magpie_interfaces/srv/VlmCommand \
  "{command: '画面中有什么物体'}"

### 3. Tracking

```bash
ros2 run tracking_pkg local_tracking_node --ros-args -r __ns:=/
```

### 4. 物体位姿

```bash
ros2 run object_pose_pkg object_pose_node --ros-args \
  -p calibration_json:="$(ros2 pkg prefix object_pose_pkg)/share/object_pose_pkg/json/2026-06-03_22-33-07_calibration_cambase.json" \
  -p camera_frame:=camera_base
```

验证:
```bash
ros2 topic echo /object_pose/target
```

### 5. GraspNet 抓取检测

```bash
ros2 run graspnet_pkg graspnet_node --ros-args \
  -p checkpoint_path:="$(ros2 pkg prefix graspnet_pkg)/share/graspnet_pkg/checkpoint-kn.tar"
```

验证:
```bash
ros2 service call /detect_grasps magpie_interfaces/srv/DetectGrasps
ros2 topic echo /grasp_candidates
```

### 6. Kalman 预测器

```bash
ros2 run kalman_predictor kalman_predictor_node --ros-args -r __ns:=/
```

### 7. RViz Marker

```bash
ros2 run object_pose_pkg object_pose_marker_node --ros-args \
  -p topic:=/object_pose/predicted
```

### 8. 动作执行器

```bash
ros2 run action_executor_pkg action_executor_node --ros-args \
  -p ee_down_orientation_x:=0.0 \
  -p ee_down_orientation_y:=1.0 \
  -p ee_down_orientation_z:=0.0 \
  -p ee_down_orientation_w:=0.0 \
  -p move_to_tracking_timeout_sec:=20.0 \
  -p move_to_z_offset:=0.22 \
  -p grip_z_clamp:=0.24
```

验证:
```bash
ros2 action list | grep execute
```

### 9. UR5 RTDE 控制器

```bash
ros2 run ur_rtde_control_pkg ur_rtde_controller_node --ros-args \
  -p robot_ip:=192.168.10.174 \
  -p speed:=0.25 \
  -p acceleration:=0.5 \
  -p timeout_sec:=30.0
```

验证:
```bash
ros2 action list | grep execute_pose
ros2 run tf2_tools view_frames  # 确认 base_link→tool0 链存在
```

### 10. Robotiq 夹爪

```bash
ros2 run gripper_pkg robotiq_2f140_node --ros-args \
  -p serial_port:=/dev/ttyUSB0 \
  -p baudrate:=115200 \
  -p slave_address:=9 \
  -p speed:=128 \
  -p force:=128
```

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
# 确认: camera_base → base_link → tool0

# 4. ActionServer 在线
ros2 action list
# 应包含: /execute_pose, /action_executor/execute

# 5. VLM 服务可用
ros2 service call /vlm/task_command magpie_interfaces/srv/VlmCommand \
  "{command: '画面中有什么物体'}"

# 6. 夹爪通信正常
ros2 topic pub /gripper std_msgs/msg/Bool "{data: false}" --once
# 夹爪应张开（无报错即通信正常）
```

## 常见启动问题

| 现象 | 原因 | 解决 |
|------|------|------|
| 相机只发 `/camera/device_status` | 驱动未 source | `source ~/Azure_Kinect_ROS_Driver/install/setup.bash` |
| `catkin_pkg` 模块未找到 | pip 包缺 | `pip install catkin_pkg empy` |
| 节点互相发现不了 | DOMAIN ID 不一致 | `echo $ROS_DOMAIN_ID`，所有终端统一 |
| UR5 连不上 | IP/RTDE 未开 | `ping <robot_ip>`，Polyscope 中启用 External Control |
| 夹爪无响应 | 串口权限 | `sudo chmod 666 /dev/ttyUSB0` 或加 udev 规则 |
| `object_pose_node` 无输出 | 深度编码非 32FC1 | `ros2 topic echo /camera/depth/image_raw --once \| grep encoding` |
