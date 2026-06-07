# Magpie 全流程启动指南

> 版本: 2026-06-06 | 适用: UR5 + Azure Kinect DK + Robotiq 2F-140

## 快速启动

```bash
# 1. 加载环境
source /opt/ros/humble/setup.bash
source ~/Azure_Kinect_ROS_Driver/install/setup.bash
source ~/magpie_ws/install/setup.bash

# 2. 启动全流程（首测建议低速）
ros2 launch magpie_bringup full_pipeline_ur5.launch.py \
  robot_ip:=192.168.10.174 \
  speed:=0.15 \
  acceleration:=0.5 \
  gripper_port:=/dev/ttyUSB0
```

---

## 启动参数

### launch 级参数（ros2 launch 时指定）

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `robot_ip` | `192.168.10.174` | UR5 控制柜 IP |
| `gripper_port` | `/dev/ttyUSB0` | Robotiq 2F-140 串口 |
| `speed` | `0.50` | moveL 线速度 (m/s)，首测建议 0.10~0.15 |
| `acceleration` | `1.2` | moveL 加速度 (m/s²) |
| `timeout_sec` | `30.0` | 单次 moveL 超时 (s) |

### action_executor 参数（在 `action_executor.yaml` 中）

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `move_to_z_offset` | `0.22` | moveTo 悬停高度偏移 (m)，在物体上方 |
| `move_to_x_offset` | `-0.05` | moveTo x 方向偏移 |
| `move_to_y_offset` | `0.02` | moveTo y 方向偏移 |
| `move_to_z_min_clamp` | `0.30` | moveTo 悬停最低 z 限制 (m) |
| `grip_z_clamp` | `0.24` | grip 下探最低 z 限制 (m) |
| `grasp_timeout_sec` | `5.0` | grasp 动作等待抓取候选超时 (s) |
| `grasp_min_score` | `0.0` | grasp 最低抓取得分阈值 (0~1) |
| `grasp_candidate_timeout_sec` | `3.0` | 抓取候选过期时间 (s) |
| `move_to_tracking_timeout_sec` | `20.0` | moveTo 视觉跟踪全过程超时 (s) |
| `ee_down_orientation_x/y/z/w` | `0/1/0/0` | 末端朝下固定姿态四元数 |

### graspnet 参数（在 `graspnet.yaml` 中）

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `use_dynamic_roi` | `true` | 根据预测位姿动态裁剪工作面 |
| `publish_debug_image` | `true` | 发布调试图到 `/graspnet/debug_image` |
| `publish_markers` | `true` | 发布 RViz MarkerArray 到 `/graspnet/markers` |
| `enable_o3d_vis` | `false` | 开启 Open3D 3D 可视化窗口（需显示器） |

---

## 启动的 11 个节点

```
Kinect → 标定TF → VLM → Tracking → 位姿 → GraspNet → Kalman → RVizMarker → 动作执行 → UR5 RTDE → 夹爪
```

| # | 节点 | 功能 |
|---|------|------|
| 0 | `azure_kinect_ros_driver` | 相机驱动 (1080P, 30FPS, 32FC1 深度) |
| 1 | `calibration_visualizer` | 发布 `base_link → camera_base` 静态 TF |
| 2 | `vlm_robot_node` | VLM 推理，服务 `/vlm/task_command` |
| 3 | `local_tracking_node` | CSRT 多目标跟踪 |
| 4 | `object_pose_node` | 2D bbox + 深度 → 3D 位姿 → `/object_pose/target` |
| 5 | `graspnet_node` | GraspNet 抓取检测 → `/graspnet/grasps` + `/graspnet/markers` |
| 6 | `kalman_predictor_node` | EKF 预测 → `/object_pose/predicted` |
| 7 | `object_pose_marker_node` | 物体位姿 RViz Marker |
| 8 | `action_executor_node` | 任务引擎 ActionServer `/action_executor/execute` |
| 9 | `ur_rtde_controller_node` | UR5 RTDE 控制，ActionServer `/execute_pose` |
| 10 | `robotiq_2f140_node` | 夹爪 Modbus RTU 控制 |

---

## 启动后验证

```bash
# 1. 节点数 (应 ≥ 11)
ros2 node list | wc -l

# 2. 相机数据到达
ros2 topic hz /camera/color/image_raw

# 3. Action 服务在线
ros2 action list
# 应包含: /execute_pose, /action_executor/execute

# 4. TF 树完整
ros2 run tf2_tools view_frames
# 确认存在: base_link → camera_base, base_link → right_arm_flange_link

# 5. VLM 服务可用
ros2 service call /vlm/task_command magpie_interfaces/srv/VlmCommand \
  "{command: '画面里有什么'}"

# 6. 夹爪通信正常（应听到动作声）
ros2 topic pub /gripper std_msgs/msg/Bool "{data: false}" --once
ros2 topic pub /gripper std_msgs/msg/Bool "{data: true}" --once

# 7. GraspNet 在位姿话题到达后正常检测
ros2 topic echo /graspnet/grasps --once
```

---

## 调试话题速查

| 话题 | 类型 | 用途 |
|------|------|------|
| `/graspnet/grasps` | `GraspCandidateArray` | 抓取候选列表（在 base_link 下） |
| `/graspnet/debug_image` | `Image` | 调试图：ROI框 + 物体位置 + 抓取得分 |
| `/graspnet/markers` | `MarkerArray` | RViz 3D 抓取姿态箭头 |
| `/object_pose/target` | `ObjectPoseArray` | 原始物体 3D 位姿 |
| `/object_pose/predicted` | `ObjectPoseArray` | EKF 滤波后物体位姿 |
| `/ur_rtde_controller/tcp_pose` | `PoseStamped` | 机械臂末端实时位姿 |

---

## 任务执行

### VLM 命令行触发

```bash
ros2 service call /vlm/task_command magpie_interfaces/srv/VlmCommand \
  "{command: '奶龙，请帮我把瓶子放到篮子里'}"
```

VLM 返回 JSON 示例：
```json
{
  "say": "目标为bottle和篮子",
  "task": "抓取bottle放入篮子",
  "acts": [["moveTo", "bottle"], ["grip", "bottle"], ["moveTo", "basket"], ["release"]],
  "objs": {"bottle": [424, 266, 567, 448], "basket": [593, 137, 824, 414]}
}
```

### 支持的动作类型

| 动作 | 参数 | 说明 |
|------|------|------|
| `moveTo` | object_name | 视觉伺服移动到物体上方悬停 |
| `grip` | object_name | 张开夹爪 → 下探到物体 → 闭合 → 抬升 |
| `release` | — | 张开夹爪 → 抬升 |
| `grasp` | — | **新增**：基于 GraspNet 抓取姿态的完整抓取流程 |

### 动作组合示例

```json
// 基础流程：定位 + 夹取 + 释放
{"acts": [["moveTo", "red_cup"], ["grip", "red_cup"], ["moveTo", "basket"], ["release"]]}

// GraspNet 直接抓取（机械臂已在物体附近时）
{"acts": [["grasp"]]}

// 混合：先定位，再用 GraspNet 精确抓取
{"acts": [["moveTo", "bottle"], ["grasp"], ["moveTo", "basket"], ["release"]]}
```

`grasp` 与 `grip` 的区别：
- `grip`：基于物体中心位姿，偏移固定距离夹取 — 简单但不精确
- `grasp`：等待 GraspNet 给出最优抓取姿态（位置+朝向+夹爪宽度），悬停→下探→闭合→抬升 — 更精确

---

## RViz 可视化配置

启动 rviz 后添加以下显示：

| 显示类型 | 话题 | 说明 |
|----------|------|------|
| Image | `/graspnet/debug_image` | GraspNet 调试图 |
| MarkerArray | `/graspnet/markers` | 抓取姿态 3D 箭头 |
| MarkerArray | `/object_pose/markers` | 物体位置标记 |
| TF | — | 显示 `camera_base`, `right_arm_flange_link` |

---

## 逐节点调试启动

当需要单独调试某个节点时，按依赖顺序启动：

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

### 1. 标定 + 物体位姿

```bash
ros2 run object_pose_pkg calibration_visualizer --ros-args \
  -p calibration_json:="$(ros2 pkg prefix object_pose_pkg)/share/object_pose_pkg/json/2026-06-06_21-18-06_calibration_cambase.json" \
  -p camera_frame:=camera_base

ros2 run object_pose_pkg object_pose_node --ros-args \
  -p calibration_json:="$(ros2 pkg prefix object_pose_pkg)/share/object_pose_pkg/json/2026-06-06_21-18-06_calibration_cambase.json" \
  -p camera_frame:=camera_base
```

### 2. VLM + Tracking + Kalman

```bash
ros2 run vlm_engine_pkg vlm_engine
ros2 run tracking_pkg local_tracking_node
ros2 run kalman_predictor kalman_predictor_node
```

### 3. GraspNet

```bash
ros2 run graspnet_pkg graspnet_node --ros-args \
  -p checkpoint_path:="$(ros2 pkg prefix graspnet_pkg)/share/graspnet_pkg/checkpoint-kn.tar" \
  -p publish_debug_image:=true \
  -p publish_markers:=true \
  -p use_dynamic_roi:=true
```

验证:
```bash
# 有预测位姿到达后应能看到抓取候选
ros2 topic echo /graspnet/grasps --once

# 查看调试图（需另外订阅显示）
ros2 topic hz /graspnet/debug_image
```

### 4. UR5 RTDE + 夹爪

```bash
ros2 run ur_rtde_control_pkg ur_rtde_controller_node --ros-args \
  -p robot_ip:=192.168.10.174 -p speed:=0.15 -p acceleration:=0.5

ros2 run gripper_pkg robotiq_2f140_node --ros-args \
  -p serial_port:=/dev/ttyUSB0
```

### 5. 动作执行器

```bash
ros2 run action_executor_pkg action_executor_node
```

---

## 常见问题

| 现象 | 原因 | 解决 |
|------|------|------|
| GraspNet 无输出 | 没有预测位姿到达，动态 ROI 裁剪掉了全部点云 | 确认 `/object_pose/predicted` 正常发布；或关掉 `use_dynamic_roi` |
| TF 变换失败 warning | `camera_frame` 参数与 camera_info 的 `frame_id` 不一致 | graspnet 已自动回退尝试两种 frame，确认 `calibration_visualizer` 在运行 |
| `/graspnet/markers` 无数据 | `publish_markers` 默认开启 | 检查参数，确认 Rviz MarkerArray 显示已添加 |
| `moveTo` 超时 | 物体位姿不稳定或机械臂速度太慢 | 检查 `/object_pose/predicted` 频率；降低 `move_to_replan_pos_thresh` |
| UR5 连不上 | 网络或 RTDE 未就绪 | `ping <robot_ip>`；示教器确认 External Control 已启动 |
| 夹爪无响应 | 串口权限 | `sudo chmod 666 /dev/ttyUSB0` 或配置 udev |
| 深度图编码不对 | Kinect 驱动参数 | 确认 `depth_unit:=32FC1` |
| `import rtde_control` 失败 | ur-rtde 未安装 | `pip install ur-rtde` |
| colcon build 报错 | 缺依赖 | `pip install catkin_pkg empy` |

---

## 速度参考

| 场景 | speed | acceleration | 说明 |
|------|-------|-------------|------|
| 调试 / 首测 | 0.10~0.15 | 0.5 | 安全低速 |
| 日常运行 | 0.25~0.40 | 1.0 | 平衡速度与安全 |
| 快速循环 | 0.50~0.80 | 1.5~2.0 | 需确认工作面无障碍 |
