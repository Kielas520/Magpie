# UR5 全管线

## 启动

```bash
# 真机
ros2 launch bringup full_pipeline_ur5.launch.py robot_ip:=192.168.10.174

# 干运行（示教闭环）
ros2 launch bringup full_pipeline_ur5.launch.py dry_run:=true
```

## 参数

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `robot_ip` | `192.168.10.174` | UR5 控制柜 IP |
| `ur_type` | `ur5` | UR 型号 |
| `dry_run` | `false` | `true`=只算不控/等待示教, `false`=真机执行 |
| `motion_duration` | `4.0` | 轨迹运动时长 (s) |
| `gripper_port` | `/dev/ttyUSB0` | Robotiq 夹爪串口 |

## 架构

```
Azure Kinect
  ↓ /camera/color, /camera/depth
VLM → Tracking → ObjectPose → Kalman → /object_pose/predicted
  ↓ /action_executor/execute
action_executor_node
  ↓ /execute_pose (PoseStamped)
ur5_ik_adapter_node (numerical IK ~0.1ms)
  ↓
  ├─ dry_run=false → /scaled_joint_trajectory_controller → UR5
  └─ dry_run=true  → /ur5_ik_adapter/target_joints → 手动示教到位 → 下一步
```

## 节点列表

| 顺序 | 节点 | 包 | 作用 |
|------|------|-----|------|
| 0 | UR5 驱动 | ur_robot_driver | TF + joint_states + scaled_joint_trajectory_controller |
| 1 | Kinect | azure_kinect_ros_driver | 彩色+深度图像 |
| 2 | 标定可视化 | object_pose_pkg | 发布 camera_base TF |
| 3 | VLM 引擎 | vlm_engine_pkg | 自然语言→JSON |
| 4 | 追踪 | tracking_pkg | CSRT 视觉追踪 |
| 5 | 物体位姿 | object_pose_pkg | 2D bbox+深度→3D |
| 6 | 卡尔曼 | kalman_predictor | 平滑+预测 |
| 7 | Marker | object_pose_pkg | RViz 物体可视化 |
| 8 | 动作执行器 | action_executor_pkg | JSON→moveTo/grip/release |
| 9 | Static TF | tf2_ros | tool0→right_arm_flange_link |
| 10 | IK 适配器 | ruckig_pkg | Cartesian→Joint IK |
| 11 | 夹爪 | gripper_pkg | Robotiq 2F-140 |

## 控制命令

```bash
# VLM 指令
ros2 service call /vlm/task_command baige_interfaces/srv/VlmCommand \
  "{command: '请抓取画面中的box'}"

# 直接 Cartesian
ros2 action send_goal /execute_pose baige_interfaces/action/ExecutePose "{
  target_pose: {
    header: {frame_id: 'base_link'},
    pose: {
      position: {x: 0.4, y: 0.0, z: 0.3},
      orientation: {x: 0.0, y: 0.707, z: 0.0, w: 0.707}
    }
  }
}"
```

## RViz

启动后 Add → By topic:
- `/object_pose_markers` (MarkerArray) — 物体彩色球+标签
- `/ur5_ik_adapter/target_joints` — 目标关节角 (需手动 Add JointState display)

## 键盘控制

```bash
# 全管线启动后另开终端
ros2 run keyboard_control_pkg keyboard_control_node

# 自定义步长
ros2 run keyboard_control_pkg keyboard_control_node \
  --ros-args -p linear_step:=0.01 -p angular_step:=0.03
```

| W/S | A/D | Q/E | U/O | I/K | J/L | 空格 | R |
|-----|-----|-----|-----|-----|-----|------|---|
| ±X | ±Y | ±Z | ±Yaw | ±Pitch | ±Roll | 急停 | 重读 |

## 常见问题

**物体 Marker 不显示**: 确认 RViz 里 Add → By topic → `/object_pose_markers`，Fixed Frame 设 `base_link`。

**IK 不输出**: 检查 VLM 是否返回了有效的 acts（看日志），或直接发 `/execute_pose` Action 目标测试。

**VLM 命令无反应**: 确认 API Key 已配（`echo $TONGYI_API_KEY`），网络可访问。
