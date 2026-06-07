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
│  4. 通过 /action_executor/execute Action 异步发送 task_json│
└──────────┬──────────────────────┬────────────────────────┘
           │                      │
     /tracking/start      /action_executor/execute
     (Service)            (Action: ExecuteTaskSequence)
           │                      │
           ▼                      ▼
┌──────────────────┐   ┌──────────────────────────────────┐
│  Tracking Node   │   │  ActionExecutorNode              │
│  (CSRT)          │   │  按序执行 acts[]:                 │
│  /tracking/result│   │    moveTo → grip → release       │
│  (bbox 话题)     │   │   PoseManager 读取物体位姿        │
└────────┬─────────┘   │   调用 /execute_pose → 机械臂    │
         │             │   发布 /gripper → 夹爪            │
         ▼             └──────────┬───────────────────────┘
┌──────────────────┐              │
│  ObjectPoseNode  │    /execute_pose (Action: ExecutePose)
│  2D bbox + 深度  │              │
│  → 反投影 3D XYZ │              ▼
│  → TF 变换       │   ┌──────────────────────────────┐
│  → 低通滤波      │   │  UR RTDE / Piper Control     │
│  /object_pose/   │   │  IK → 轨迹 → 电机执行         │
│   target         │   │  TF: base_link→flange_link    │
└────────┬─────────┘   └──────────────────────────────┘
         │
         ▼
┌──────────────────┐
│  Kalman 预测器   │
│  12 态 EKF       │
│  /object_pose/   │
│   predicted      │
└──────────────────┘

同时（并行链路）：
┌──────────────────┐
│  GraspNet 检测   │  ← RGB-D → PointNet2 → 抓取候选
│  graspnet_node   │
│  /detect_grasps  │
│  /grasp_candidates│
└──────────────────┘
```


## 各阶段详解

### 1. VLM 推理 (vlm_engine_pkg)

- 订阅 `/camera/color/image_raw`，编码为 base64
- 发送到 VLM API (OpenAI 兼容协议，支持 DashScope/智谱/本地 vLLM)
- 返回 JSON: `{say, task, acts: [["moveTo","obj"],...], objs: {obj: [x1,y1,x2,y2]}}`
- `objs` 中的 bbox 为 0-1000 归一化坐标，传给 tracking 节点
- 提供 `/vlm/task_command` Service 作为外部调用入口

### 2. 视觉追踪 (tracking_pkg)

- 接收 `/tracking/start` Service 请求，用 CSRT 算法多目标追踪
- 发布 `/tracking/result` (TrackingResult) — 实时更新每个物体的 bbox
- 支持本地 OpenCV CSRT 和远程 PyTracking (ZMQ) 两种模式

### 3. 3D 位姿估计 (object_pose_pkg)

- 订阅 `/camera/color/image_raw`, `/camera/depth/image_raw`, `/camera/depth/camera_info`, `/tracking/result`
- 从 bbox 底部 1/3 区域取深度 ROI，做可配置分位数滤波 (默认 10%)
- 反投影公式: `X=(u-cx)*Z/fx, Y=(v-cy)*Z/fy, Z=depth`
- TF 变换 `camera_base` → `base_link`
- 一阶低通滤波 (alpha=0.3), 超时剔除 (0.5s)
- 发布 `/object_pose/target` (ObjectPoseArray) + 动态 TF (物体名)

### 3.5. GraspNet 抓取检测 (graspnet_pkg)

- 订阅 `/camera/color/image_raw`, `/camera/depth/image_raw`, `/camera/depth/camera_info`
- PointNet2 推理 → 抓取候选列表（得分排序 + NMS 过滤）
- 注册 `/detect_grasps` Service（按需触发）→ 返回 `GraspCandidateArray`
- 持续发布 `/grasp_candidates` 话题

### 4. 卡尔曼预测 (kalman_predictor)

- 订阅 `/object_pose/target` → 卡尔曼滤波器平滑
- 发布 `/object_pose/predicted` (ObjectPoseArray)
- 为 moveTo 的视觉伺服提供更稳定的位姿估计

### 5. 动作执行 (action_executor_pkg)

- `/action_executor/execute` ActionServer，接收 VLM task_json
- 按序执行 `acts[]` 中的每个动作，fail-fast 策略
- **moveTo**: 视觉伺服闭环，远场追踪(动态重规划, 位移>4cm重发目标) → 近场锁定(XY<8cm 或 Z足够近)
- **grip**: 张开夹爪 → 下探(物体Z - grip_z_clamp, 电子围栏≥0.24m) → 闭合 → 随机抬升0.05-0.10m
- **release**: 张开夹爪 → 抬升

### 6. 机械臂控制

**UR5 (RTDE)**: `/execute_pose` → `ur_rtde_controller_node` → `moveL()` → TCP:30004 → UR5 内置 IK + 轨迹规划

**Piper (CAN)**: `/execute_pose` → `piper_control_node` → `EndPoseCtrl()` → piper_sdk (内部 IK) → CAN 总线

### 7. 夹爪控制

- `/gripper` (Bool): True=闭合, False=张开
- UR5 场景: `robotiq_2f140_node` 通过 Modbus RTU 串口控制
- Piper 场景: `piper_control_node` 通过 CAN 控制内置夹爪

## 关键 ROS 2 接口

| 名称 | 类型 | 用途 |
|------|------|------|
| `/vlm/task_command` | Service (VlmCommand) | 自然语言指令入口 |
| `/tracking/start` | Service (StartTracking) | 启动 CSRT 追踪 |
| `/tracking/stop` | Service (StopTracking) | 停止追踪 |
| `/tracking/result` | Topic (TrackingResult) | 实时 bbox 输出 |
| `/object_pose/target` | Topic (ObjectPoseArray) | 3D 物体位姿 |
| `/object_pose/predicted` | Topic (ObjectPoseArray) | Kalman 预测位姿 |
| `/action_executor/execute` | Action (ExecuteTaskSequence) | 任务序列执行 |
| `/execute_pose` | Action (ExecutePose) | 末端位姿控制 |
| `/gripper` | Topic (Bool) | 夹爪控制 |
| `/go_home` | Service (Trigger) | 回零 |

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
source /home/tsingtech/Azure_Kinect_ROS_Driver/install/setup.bash
source install/setup.bash

# UR5 方案
ros2 launch magpie_bringup full_pipeline_ur5.launch.py robot_ip:=192.168.10.174

# 调整速度
ros2 launch magpie_bringup full_pipeline_ur5.launch.py \
  robot_ip:=192.168.10.174 rtde_speed:=0.5 rtde_accel:=2.0
```

## 已知限制

- 不支持 Cancel 中途中断动作序列
- grip 电子围栏硬编码 (`grip_z_clamp=0.24m`)
- 夹爪朝向固定 (ee_down_orientation)，不根据物体实际朝向调整
- VLM→ActionExecutor 发送有延迟 (sleep 后检查 server)
