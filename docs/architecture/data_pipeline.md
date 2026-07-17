# 数据流与 Pipeline 详解

## 架构版本

| Version | Perception | Tracking | Pose | Kalman | GlobalPlanner | Status |
|---------|-----------|----------|------|--------|---------------|--------|
| v2 | VLM→OSTrack | OSTrack-256 | Depth backproject | 6D CV | 沿轴分解 | 回退可用 |
| v3 | VLM→Coordinator | Cutie+FP | FoundationPose 6D | 15D dual-source | 6D 动态轴 | 当前主流程 |

---

## v3: FoundationPose 6D 管线 (当前主流程)

### 总体架构

```
User (文本指令)
  │  ros2 service call /vlm/task_command
  ▼
┌──────────────────────────────────────────────────────────┐
│  VlmRobotNode (vlm_engine_pkg/magpie_inference.py)         │
│  1. 获取 /camera/color/image_raw → base64 编码            │
│  2. 发送给 VLM API → 返回 JSON {acts, objs}               │
│  3. objs 非空 → 调用 /foundation_pose/init 触发 6D 管线   │
│  4. 通过 Topic /executor/task_json fire-and-forget 发送  │
└──────────┬──────────────────────┬────────────────────────┘
           │                      │
     /foundation_pose/init  /executor/task_json
     (Service)              (Topic, String)
           │                      │
           ▼                      ▼
┌──────────────────────────┐  ┌─────────────────────────────┐
│  FoundationPose          │  │  GlobalPlannerNode           │
│  Coordinator             │  │  状态机: GOHOME→IDLE→MOVING→│
│                          │  │          GRIPPING→RELEASING  │
│  首帧管线:               │  │  /arm_cmd → 机械臂          │
│    SAM-HQ 分割           │  │  /gripper → 夹爪             │
│    → Hunyuan3D mesh      │  └──────────────┬──────────────┘
│    → FP register (6D)    │                 │
│    → Cutie init (2D)     │    /arm_cmd (Topic, ArmCmd)
│                          │    mode=goto → moveL/servoJ
│  跟踪循环:               │    mode=track → servoL (50Hz)
│    Cutie 30Hz mask       │    mode=stop → servoStop
│    FP 5Hz async 6D       │                 ▼
│                          │  ┌──────────────────────────────┐
│  /object_pose/target     │  │  UR RTDE + Ruckig            │
│    (FP 6D, camera系)     │  │  Cartesian: Ruckig + servoL  │
│  /object_pose/cutie_pos  │  │  Joint: IK + JointRuckig     │
│    (Cutie 3D, camera系)  │  └──────────────────────────────┘
└──────────┬───────────────┘
           │
           ▼
┌──────────────────────────┐
│  Kalman Predictor         │
│  15D EKF 双源融合:        │
│    update_6d(FP pose)    │
│    update_xyz(Cutie pos)  │
│  状态: [x, vx, y, vy,     │
│         z, vz, r, vr,    │
│         p, vp, y, vy,    │
│         ox, oy, oz]       │
│  输出: base_link 系 6D    │
│  /object_pose/predicted   │
└──────────┬───────────────┘
           │
           ▼ GlobalPlanner (6D 动态抓取轴)
```

### 阶段详解 (v3)

#### 1. VLM 推理 (同 v2)
- 订阅 `/camera/color/image_raw`，编码 base64
- 发送 VLM API，返回 JSON: `{acts, objs: {name: [x1,y1,x2,y2]}}`
- **v3 新增**: objs 非空时调用 `/foundation_pose/init` 服务触发 FP 6D 管线

#### 2. FoundationPose Coordinator (首帧管线)

- 接收 `/foundation_pose/init` 请求 → `_init_callback()`
- 为每个物体创建 `ObjectSession`:
  1. **SAM-HQ 分割**: 发送 bbox + 图像 → 获取实例 mask
  2. **Hunyuan3D mesh 生成**: 发送 RGBA (mask + RGB) → 获取 GLB mesh → 缓存到 `meshes/`
  3. **FP register**: 发送 mesh + 图像 + mask → 获取初始 6D 位姿
  4. **Cutie init**: 用 mask 初始化 Cutie VOS 模型，开始 2D 跟踪
  5. `gravity_snap`: 将物体最近垂直的 mesh 轴 snap 到世界 Z 轴
- 成功初始化后设置 `session.active = True`

#### 3. 跟踪循环 (v3)

- **Cutie 2D mask 跟踪** (每帧 ~30Hz):
  - `cutie_engine.step(rgb)` → 每帧输出物体 mask
  - mask center + depth → 3D XYZ (camera 系)
  - 发布到 `/object_pose/cutie_pos`

- **FP 6D 异步跟踪** (~5Hz, 由 `fp_interval` 控制):
  - 发送 `track_one` 到 FP ZMQ 服务端
  - 收到 6D 位姿 → 发布到 `/object_pose/target`
  - 异步非阻塞：FP 结果晚到不阻塞 Cutie 帧

- **多物体支持**: 每个物体独立 session，共享 Cutie 单例模型（batch 推理）

#### 4. Kalman 15D 双源融合

- **状态向量**: `[x, vx, y, vy, z, vz, roll, v_roll, pitch, v_pitch, yaw, v_yaw, offset_x, offset_y, offset_z]`
- **双测量源**:
  - `update_6d(pos, quat)`: 从 `/object_pose/target` 更新（FP 6D，~5Hz）
  - `update_xyz(x, y, z)`: 从 `/object_pose/cutie_pos` 更新（Cutie 3D，~30Hz）
- **offset 学习**: `ox, oy, oz` 学习 Cutie 表面点与 FP 原点之间的系统偏差
- **坐标系**: 滤波在 camera 系执行，输出 TF 到 base_link 系
- 发布 `/object_pose/predicted` (ObjectPoseArray)

#### 5. GlobalPlanner (v3 6D 抓取)

- **v3 新增**: 基于物体 6D 朝向的动态抓取轴
  - `axis_align.py`: 从物体朝向计算 approach axis（多候选匹配）
  - 抓取姿态构建: 根据 approach axis 旋转 EE 到抓取朝向
  - `grasp_feasibility.py`: 检查物体截面是否适配夹爪开口
- **动态轴替代固定朝向**: `use_dynamic_orientation` 参数控制
- 状态机不变: GOHOME → IDLE → MOVING → GRIPPING → RELEASING

#### 6. 机械臂与夹爪 (同 v2)
- UR5: `/arm_cmd` → `ur_rtde_controller_node` → servoL/moveL/servoJ
- 夹爪: `/gripper` → `robotiq_2f140_node` → Modbus RTU

### V3 ROS 2 接口

| 名称 | 类型 | 用途 |
|------|------|------|
| `/foundation_pose/init` | Service (InitFoundationPose) | 触发 FP 6D 首帧管线 |
| `/object_pose/target` | Topic (ObjectPoseArray) | FP 6D 位姿 (camera 系) |
| `/object_pose/cutie_pos` | Topic (ObjectPoseArray) | Cutie 3D 位姿 (camera 系) |
| `/object_pose/predicted` | Topic (ObjectPoseArray) | Kalman 15D 融合输出 (base_link 系) |
| `/foundation_pose/debug_mask` | Topic (Image) | Cutie mask 可视化 |
| `/foundation_pose/debug_fp_bbox` | Topic (Image) | FP 3D bbox 投影可视化 |

### V3 远程服务

Magpie 本机通过 ZMQ/HTTP 连接到 GPU 服务器 `192.168.10.242`:

| 服务 | 类型 | 端口 | 说明 |
|------|------|------|------|
| FoundationPose | ZMQ REQ/REP | 5555 | register / track_one / track_seq / reset |
| SAM-HQ | HTTP | 9003 | /segment → mask |
| Hunyuan3D Internal | HTTP | 18083 | /generate → GLB |
| Hunyuan3D Wrapper | HTTP | 18081 | /generate → 封装的 GLB + 进度 |

启动详见 [bringup.md](../startup/bringup.md)。

---

## v2: OSTrack + 深度投影管线 (回退方案)

### 总体架构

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

### 各阶段详解 (v2)

#### 1. VLM 推理 (vlm_engine_pkg)
- 订阅 `/camera/color/image_raw`，编码为 base64
- 发送到 VLM API (OpenAI 兼容协议，支持 DashScope/智谱/本地 vLLM)
- 返回 JSON: `{say, task, acts: [["moveTo","obj"],...], objs: {obj: [x1,y1,x2,y2]}}`
- `objs` 中的 bbox 为 0-1000 归一化坐标，传给 tracking 节点
- 提供 `/vlm/task_command` Service 作为外部调用入口

#### 2. 视觉追踪 (tracking_pkg)
- 接收 `/tracking/start` Service 请求，用 OSTrack (ViT-B/256) 算法多目标追踪
- 支持 `track_batch()`：一次 forward 推理所有 session，批量处理
- 发布 `/tracking/result` (TrackingResult) — 实时更新每个物体的 bbox
- 支持 `/tracking/stop` Service 停止追踪

#### 3. 3D 位姿估计 (object_pose_pkg)
- 订阅 `/camera/depth/image_raw`, `/camera/depth/camera_info`, `/tracking/result`
- 批处理模式 (v2)：缓存 `/tracking/result` 全量对象 → 深度帧到达时统一计算
- 从 bbox 底部 1/3 区域取深度 ROI，做可配置分位数滤波 (默认 25%)
- 反投影公式: `X=(u-cx)*Z/fx, Y=(v-cy)*Z/fy, Z=depth`
- TF 变换 `camera_base` → `base_link`
- 一阶低通滤波 (alpha=0.3), 超时剔除 (0.5s), 跟踪缓存超时 (2.0s)
- 临近距离冻结：物体间距 < `proximity_freeze_distance`(0.05m) 时停止更新
- 发布 `/object_pose/target` (ObjectPoseArray) + 动态 TF
- 提供 `/object_pose/stop` Service 清空缓存

#### 4. 卡尔曼预测 (kalman_predictor)
- 订阅 `/object_pose/target` → Kalman6D 滤波器平滑 + 前馈预测
- 发布 `/object_pose/predicted` (ObjectPoseArray)
- 提供 `/kalman/stop` Service（3s 超时自动恢复）

#### 5. 全局规划器 (global_planner_pkg)
- 订阅 `/executor/task_json` Topic (String)，接收 VLM task_json
- 状态机: GOHOME → IDLE → MOVING → GRIPPING → RELEASING
- 纯 Topic 通信，无 Action 嵌套
- moveTo (MOVING): 50Hz track + 沿对齐轴分解判定逼近 + 稳定检测
- grip (GRIPPING): 沿轴下探，垂轴判定逼近 + 沿轴判定深度 + workspace 截停兜底
- release (RELEASING): 张开夹爪 → 沿轴抬升
- 唯一限位：`clamp_to_workspace` (ConvexHull 射线求交)
- 抢占模型: 新 JSON 任务随时抢占当前任务

#### 6. 机械臂控制
- **UR5 (RTDE)**: `/arm_cmd` → `ur_rtde_controller_node` → mode=goto→moveL(); mode=track→servoL(); mode=stop→servoStop() → TCP:30004
- **Piper (CAN)**: `/arm_cmd` → `piper_control_node` → `EndPoseCtrl()` → CAN 总线

#### 7. 夹爪控制
- `/gripper` (Bool): True=闭合, False=张开
- UR5 场景: `robotiq_2f140_node` → Modbus RTU 串口

### 关键 ROS 2 接口 (v2)

| 名称 | 类型 | 用途 |
|------|------|------|
| `/vlm/task_command` | Service (VlmCommand) | 自然语言指令入口 |
| `/tracking/start` | Service (StartTracking) | 启动 OSTrack 追踪 |
| `/tracking/stop` | Service (StopTracking) | 停止追踪 |
| `/tracking/result` | Topic (TrackingResult) | 实时 bbox 输出 |
| `/object_pose/target` | Topic (ObjectPoseArray) | 3D 物体位姿 |
| `/object_pose/predicted` | Topic (ObjectPoseArray) | Kalman 6D 预测位姿 |
| `/object_pose/stop` | Service (StopTracking) | 清空位姿缓存 |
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

支持的 action 类型: `moveTo`, `grip`, `release`, `moveOut`

---

## 已知限制

- v3: Cutie VOS 模型 VRAM 需求大（~10GB+）；Hunyuan3D 首次 mesh 生成需 ~2min
- v3: FP ZMQ REQ/REP 协议与服务端版本耦合，未来可能需要同步升级
- v2: 夹爪朝向固定 (ee_down_orientation)，不根据物体实际朝向调整
- v2: `action_executor_pkg` 和 `voice_command_pkg` 已移除（不在 src 中）