# global_planner 新架构启动指南

> 适用版本：v2 (Topic 驱动，无 ROS Action)
> 日期：2026-06-08

## 架构概览

```
Camera → VLM → Tracking → 位姿 → Kalman → Global Executor → UR5 RTDE (servoL)
                                              │
                                              ├── /arm_cmd (Topic) → ur_rtde_control
                                              ├── /gripper (Topic) → 夹爪
                                              ├── /executor/state (Topic) → VLM (反馈)
                                              └── ◀ /object_pose/predicted ← Kalman
```

与 v1 旧架构关键区别：不再有 Action（`/execute_pose`、`/action_executor/execute`），全部改为 Topic 通信。

## 一键启动

```bash
source /opt/ros/humble/setup.bash
source ~/Azure_Kinect_ROS_Driver/install/setup.bash
source install/setup.bash

ros2 launch magpie_bringup full_pipeline_ur5_v2.launch.py \
  robot_ip:=192.168.10.174 \
  speed:=0.25 \
  acceleration:=0.5 \
  gripper_port:=/dev/ttyUSB0
```

**启动行为**：global_planner 启动后自动执行 gohome（moveL 到位 + 打开夹爪），进入 IDLE 等待任务。

## 发送任务

```bash
ros2 service call /vlm/task_command magpie_interfaces/srv/VlmCommand \
  "{command: '请帮我把纸巾放到篮子里'}"
```

VLM 返回 JSON → 自动发布到 `/executor/task_json` → global_planner 接管。fire-and-forget，不阻塞 /vlm/task_command 响应。

## 启动参数

### bringup 层

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `robot_ip` | `192.168.10.174` | UR5 控制柜 IP |
| `gripper_port` | `/dev/ttyUSB0` | Robotiq 2F-140 串口 |
| `speed` | `0.50` | moveL 线速度（gohome 用），servoL 不受此限制 |
| `acceleration` | `1.2` | moveL 加速度 |

### global_planner 参数（`global_planner.yaml`）

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `grasp_circle_radius` | `0.10` | 约束圆半径（m），触发抓取 |
| `z_safety_height` | `0.35` | 远场 Z 安全高度平面（m） |
| `move_to_z_min_clamp` | `0.24` | 下探硬限位（m），末端绝不低于此值 |
| `track_z_offset` | `0.05` | moveTo 悬停时在物体上方的 Z 轴偏移量（m） |
| `grip_z_offset` | `0.17` | 抓取下探量（m），Z = 物体 Z + 此值 |
| `grip_z_clamp` | `0.14` | grip 下探最低 Z 硬限位（m），防撞桌面 |
| `lift_z_margin` | `0.10` | grip 完成后抬升量（m），加在 grip 目标 Z 上 |
| `approach_x_offset` | `-0.06` | 从物体前表面向中心补偿的 X 轴接近中心偏移（m） |
| `approach_y_offset` | `-0.02` | Y 轴接近中心偏移（m） |
| `move_to_stable_thresh` | `0.02` | 物体移动超过此距离（m）重置稳定计时 |
| `move_to_stable_timeout` | `3.0` | 物体稳定此时间（s）后退出跟踪并触发抓取 |
| `servol_lookahead_time` | `0.08` | UR5 servoL lookahead（s） |
| `servol_gain` | `300.0` | UR5 servoL gain（100-500） |
| `arm_cmd_rate` | `50.0` | arm_cmd 发布频率（Hz） |
| `ur5_gohome_pose` | `[-0.0078, -0.1653, 0.4332, -0.3864, -0.9223, -0.0093, 0.0005]` | 复位位姿 [x,y,z,qx,qy,qz,qw] |
| `workspace_corners` | 8×3 零值 | 工作空间边界，真机交互示教 |
| `move_to_timeout_sec` | `20.0` | 单次 moveTo 超时（s） |
| `pose_timeout_sec` | `3.0` | 位姿过期时间（s） |
| `gripper_grip_check_timeout` | `3.0` | 夹爪闭合状态检测超时时间（s） |
| `gripper_release_check_timeout` | `3.0` | 夹爪打开状态检测超时时间（s） |

## bringup 启动的节点

| # | 节点名 | 包 | 作用 |
|---|--------|-----|------|
| 0 | `k4a_ros_device_node` | `azure_kinect_ros_driver` | RGB-D 相机 (1080P, 30FPS) |
| 1 | `calibration_visualizer` | `object_pose_pkg` | 相机外参标定 |
| 2 | `vlm_robot_node` | `vlm_engine_pkg` | VLM 推理，发布 `/executor/task_json` |
| 3 | `local_tracking_node` | `tracking_pkg` | CSRT 多目标跟踪 |
| 4 | `object_pose_node` | `object_pose_pkg` | 2D→3D 位姿，`/object_pose/target` |
| 5 | `kalman_predictor_node` | `kalman_predictor` | EKF，`/object_pose/predicted` |
| 6 | `object_pose_marker_node` | `object_pose_pkg` | RViz 3D 标记 |
| 7 | `global_planner_node` | `global_planner_pkg` | **核心** 状态机 + Topic 下发 |
| 8 | `ur_rtde_controller_node` | `ur_rtde_control_pkg` | UR5 (servoL/moveL)，TF，joint_states |
| 9 | `robotiq_2f140_node` | `gripper_pkg` | 夹爪（激活后自动 release） |

## 逐节点启动（调试用）

### 0-6. 相机 → Kalman（与 v1 相同）

参考旧架构 `bringup.md` 第 0-6 步。

### 7. 全局执行器

```bash
ros2 launch global_planner_pkg global_planner.launch.py
```

或参数覆盖：

```bash
ros2 run global_planner_pkg global_planner_node --ros-args \
  -p grasp_circle_radius:=0.15 \
  -p z_safety_height:=0.30 \
  -p arm_cmd_rate:=50.0
```

验证：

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

验证：

```bash
ros2 topic echo /ur_rtde_controller/tcp_pose
ros2 run tf2_tools view_frames      # 确认 base_link→right_arm_flange_link存在

# 手动测试 goto
ros2 topic pub --once /arm_cmd magpie_interfaces/msg/ArmCmd \
  "{target_pose: {header: {frame_id: 'base_link'}, pose: {position: {x: 0.3, y: 0.0, z: 0.5}, orientation: {w: 1.0}}}, mode: 'goto'}"

# 手动测试 servoL (50Hz 跟踪)
ros2 topic pub --rate 50 /arm_cmd magpie_interfaces/msg/ArmCmd \
  "{target_pose: {header: {frame_id: 'base_link'}, pose: {position: {x: 0.4, y: 0.1, z: 0.3}, orientation: {w: 1.0}}}, mode: 'track'}"
```

### 9. Robotiq 夹爪（与 v1 相同）

```bash
ros2 run gripper_pkg robotiq_2f140_node --ros-args \
  -p serial_port:=/dev/ttyUSB0
```

新版本激活后自动 release 打开夹爪。

## 启动后验证

```bash
# 1. 节点数 (应 >= 10)
ros2 node list | wc -l

# 2. 新架构 Topic
ros2 topic list | grep -E "executor|arm_cmd"
# 应包含: /executor/task_json, /executor/state, /arm_cmd

# 3. 状态机
ros2 topic echo /executor/state --once
# 应显示: IDLE

# 4. TF 树
ros2 run tf2_tools view_frames
# 确认: camera_base → base_link → right_arm_flange_link

# 5. VLM 测试
ros2 service call /vlm/task_command magpie_interfaces/srv/VlmCommand \
  "{command: '画面中有什么物体'}"

# 6. 夹爪
ros2 topic pub /gripper std_msgs/msg/Bool "{data: false}" --once
```

## v1 → v2 接口对照

| 功能 | v1 (Action) | v2 (Topic) |
|------|-----------|-----------|
| VLM → executor | `/action_executor/execute` Action | `/executor/task_json` (String) |
| 执行反馈 | Action Feedback | `/executor/state` (String) |
| executor → UR5 | `/execute_pose` Action | `/arm_cmd` (ArmCmd: PoseStamped + mode) |
| moveTo 跟踪 | 每帧 Action goal + replan | 50Hz servoL 位姿流 |
| gohome | 无 | moveL，启动自动执行 |
| 启动行为 | 无 | 自动 gohome → IDLE |

## 真机首次上机 checklist

1. [ ] UR5 示教到安全复位位姿，运行 `python3 tools/ur5_gohome_pose.py` 写入 TCP 位姿到 `global_planner.yaml`
2. [ ] 标定工作空间 8 角点，填入 `workspace_corners`
3. [ ] 修改 `grasp_circle_radius` 为法兰到夹爪中心实测值
4. [ ] 夹爪串口权限: `sudo chmod 666 /dev/ttyUSB0`
5. [ ] 启动全流程，观察状态机: `ros2 topic echo /executor/state`
6. [ ] 确认 GOHOME 完成 → IDLE 后 arm_cmd 停止下发
7. [ ] 发送 VLM 测试指令

## 常见问题

| 现象 | 原因 | 解决 |
|------|------|------|
| 状态机卡在 GOHOME | gohome 位姿不正确或 UR5 未连接 | 检查 `/ur_rtde_controller/tcp_pose` |
| servoL 报错 | RTDE 断连 | ping UR5 IP；确认 ExternalControl 运行 |
| 物体丢失进 GOHOME | 位姿超时 | 检查 `/object_pose/predicted`；增大 `pose_timeout_sec` |
| VLM 发命令无反应 | Topic 名不匹配 | `ros2 topic echo /executor/task_json` 确认消息到达 |
| `/arm_cmd` 无订阅者 | ur_rtde_controller 未启动 | `ros2 node list \| grep ur_rtde` |
| servoL 抖动 | gain 太高或 lookahead 太短 | 降 `servol_gain` 到 200，升 lookahead 到 0.12 |
