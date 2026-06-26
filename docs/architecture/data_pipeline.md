# 数据流与 Pipeline 详解

## 总体架构

```
User (文本指令)
  │  ros2 service call /vlm/task_command
  ▼
┌──────────────────────────────────────────────────────────┐
│  VlmRobotNode (vlm_engine_pkg/magpie_inference.py)         │
│  1. 获取 /camera/color/image_raw → base64 编码            │
│  2. 发送给 Qwen3-VL API → 返回 JSON {acts, objs}          │
│  3. objs 非空 → 调用 /tracking/start 启动视觉追踪         │
│  4. 通过 Topic /executor/task_json fire-and-forget 发送  │
└──────────┬──────────────────────┬────────────────────────┘
           │                      │
     /tracking/start       /executor/task_json
     (Service)             (Topic, String)
           │                      │
           ▼                      ▼
┌──────────────────┐   ┌──────────────────────────────────┐
│  Tracking Node   │   │  GlobalPlannerNode               │
│  (OSTrack)       │   │  状态机: GOHOME→IDLE→MOVING→    │
│  /tracking/result│   │         GRIPPING→RELEASING       │
│  (bbox 话题)     │   │  Topic 驱动, fire-and-forget    │
└────────┬─────────┘   │   发布 /arm_cmd → 机械臂        │
         │             │   发布 /gripper → 夹爪            │
         ▼             └──────────┬───────────────────────┘
┌──────────────────┐              │
│  ObjectPoseNode  │     /arm_cmd (Topic, ArmCmd)
│  2D bbox + 深度  │     mode=goto → moveL / IK+servoJ
│  → 反投影 3D XYZ │     mode=track → servoL (50Hz)
│  → TF 变换       │              ▼
│  → 低通滤波      │   ┌──────────────────────────────┐
│  → 批处理模式    │   │  UR RTDE                     │
│  /object_pose/   │   │  Ruckig 插值 + servoL/moveL  │
│   target         │   │  TF: base_link→flange_link    │
└─────────┬────────┘   └──────────────────────────────┘
          │
  /object_pose/predicted (Kalman 6D 预测平滑)
```

## 各阶段详解

### 1. VLM 推理 (vlm_engine_pkg)

- 订阅 `/camera/color/image_raw`，编码为 base64
- 发送到 VLM API (OpenAI 兼容协议，支持 DashScope/智谱/本地 vLLM)
- 返回 JSON: `{say, task, acts: [["moveTo","obj"],...], objs: {obj: [x1,y1,x2,y2]}}`
- `objs` 中的 bbox 为 0-1000 归一化坐标，传给 tracking 节点
- 提供 `/vlm/task_command` Service 作为外部调用入口

### 2. 视觉追踪 (tracking_pkg)

- 接收 `/tracking/start` Service 请求，用 OSTrack (ViT-B/256) 算法多目标追踪
- 支持 `track_batch()`：一次 forward 推理所有 session，批量处理
- 发布 `/tracking/result` (TrackingResult) — 实时更新每个物体的 bbox
- 支持 `/tracking/stop` Service 停止追踪

### 3. 3D 位姿估计 (object_pose_pkg)

- 订阅 `/camera/depth/image_raw`, `/camera/depth/camera_info`, `/tracking/result`
- **批处理模式 (v2)**：缓存 `/tracking/result` 全量对象 → 深度帧到达时统一计算所有已缓存对象的 3D 位姿，解决 ≥3 个对象时位姿丢失问题
- 从 bbox 底部 1/3 区域取深度 ROI，做可配置分位数滤波 (默认 25%)
- 反投影公式: `X=(u-cx)*Z/fx, Y=(v-cy)*Z/fy, Z=depth`
- TF 变换 `camera_base` → `base_link`
- 一阶低通滤波 (alpha=0.3), 超时剔除 (0.5s), 跟踪缓存超时 (2.0s)
- 临近距离冻结：物体间距 < `proximity_freeze_distance`(0.05m) 时停止更新
- 发布 `/object_pose/target` (ObjectPoseArray) + 动态 TF (物体名)
- 提供 `/object_pose/stop` Service 清空缓存并停止处理
- 调试参数：`debug_depth`, `debug_freeze`（默认关闭）

### 4. 卡尔曼预测 (kalman_predictor)

- 订阅 `/object_pose/target` → Kalman6D 滤波器平滑 + 前馈预测
- 发布 `/object_pose/predicted` (ObjectPoseArray)
- 提供 `/kalman/stop` Service 清空 tracker 并停止处理（3s 超时自动恢复）
- 为 moveTo 的视觉伺服提供更稳定的位姿估计

### 5. 全局规划器 (global_planner_pkg)

- 订阅 `/executor/task_json` Topic (String)，接收 VLM task_json
- 状态机: GOHOME → IDLE → MOVING → GRIPPING → RELEASING
- 纯 Topic 通信，无 Action 嵌套
- **moveTo (MOVING)**: 50Hz track 位姿流 + **沿对齐轴分解**判定逼近 + 稳定检测
- **grip (GRIPPING)**: 沿轴下探，垂轴判定逼近 + 沿轴判定深度 + workspace 截停兜底
- **release (RELEASING)**: 张开夹爪 → 沿轴抬升（跟随实际下探量）
- 唯一限位：`clamp_to_workspace` (ConvexHull 射线求交)
- 抢占模型: 新 JSON 任务随时抢占当前任务

### 6. 机械臂控制

**UR5 (RTDE)**: `/arm_cmd` (Topic) → `ur_rtde_controller_node` → mode=goto → `moveL()`; mode=track → `servoL()`; mode=stop → `servoStop()` → TCP:30004 → UR5 内置 IK + 轨迹规划
> **注意**：CycloneDDS 因绑定 `lo` 接口导致 UR 臂网络断连，已于 2026-06-26 禁用，当前使用默认 Fast-DDS 中间件。

**Piper (CAN)**: `/arm_cmd` → `piper_control_node` → `EndPoseCtrl()` → piper_sdk (内部 IK) → CAN 总线

### 7. 夹爪控制

- `/gripper` (Bool): True=闭合, False=张开
- UR5 场景: `robotiq_2f140_node` 通过 Modbus RTU 串口控制
- Piper 场景: `piper_control_node` 通过 CAN 控制内置夹爪

## 关键 ROS 2 接口

| 名称 | 类型 | 用途 |
|------|------|------|
| `/vlm/task_command` | Service (VlmCommand) | 自然语言指令入口 |
| `/tracking/start` | Service (StartTracking) | 启动 OSTrack 追踪 |
| `/tracking/stop` | Service (StopTracking) | 停止追踪 |
| `/tracking/result` | Topic (TrackingResult) | 实时 bbox 输出 |
| `/object_pose/target` | Topic (ObjectPoseArray) | 3D 物体位姿 |
| `/object_pose/predicted` | Topic (ObjectPoseArray) | Kalman 6D 预测位姿 |
| `/object_pose/stop` | Service (StopTracking) | 清空位姿缓存 + 停止标志 |
| `/kalman/stop` | Service (StopTracking) | 清空卡尔曼 tracker |
| `/executor/task_json` | Topic (String) | VLM → global_planner 任务图 |
| `/executor/state` | Topic (String) | 状态机反馈 |
| `/arm_cmd` | Topic (ArmCmd) | 末端位姿控制 (mode=goto/track/stop) |
| `/gripper` | Topic (Bool) | 夹爪控制 |
| `/gripper_status` | Topic (String) | 夹爪状态反馈 |

## VLM JSON 协议

```json
{
  "say": "好的，我看到了红色水杯",
  "task": "抓取红色水杯",
  "acts": [["moveTo", "red_cup"], ["grip", "red_cup"], ["release"]],
  "objs": {"red_cup": [248, 497, 383, 912]}
}
```

支持的 action 类型: `moveTo`, `grip`, `release`（`moveOut`, `clean`, `handOver` 尚未实现）

## 全流程启动

```bash
source /opt/ros/humble/setup.bash
source ~/Azure_Kinect_ROS_Driver/install/setup.bash
source install/setup.bash

# UR5 方案
ros2 launch magpie_bringup full_pipeline_ur5.launch.py robot_ip:=192.168.10.174

# 调整速度
ros2 launch magpie_bringup full_pipeline_ur5.launch.py \
  robot_ip:=192.168.10.174 speed:=0.5 acceleration:=2.0
```

## 已知限制

- 夹爪朝向固定 (ee_down_orientation)，不根据物体实际朝向调整
- FoundationPose 6-DoF 位姿估计尚在实验阶段
