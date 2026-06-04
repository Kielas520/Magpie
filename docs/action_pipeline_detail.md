# Action Pipeline 详解：从 VLM 指令到机械臂执行

## 1. 总体架构

```
User (文本指令)
  │  ros2 service call /vlm/task_command {command: "拿起红杯子"}
  ▼
┌──────────────────────────────────────────────────────────┐
│  VlmRobotNode (vlm_engine_pkg/magpie_inference.py)        │
│  1. 获取 /camera/color/image_raw 图像                    │
│  2. 编码为 base64 → 发送给 Qwen3-VL API                  │
│  3. VLM 返回 JSON: {acts, objs, say, task}                │
│  4. 调用 /tracking/start 启动 CSRT 目标追踪              │
│  5. 通过 ROS2 Action (/action_executor/execute)          │
│     异步发送 task_json 到 ActionExecutor                 │
└────────────────────────────────┬─────────────────────────┘
                                 │
              ROS2 Action: /action_executor/execute
              ActionType: magpie_interfaces/ExecuteTaskSequence
              goal.task_json = VLM JSON string
                                 │
                                 ▼
┌──────────────────────────────────────────────────────────┐
│  ActionExecutorNode (action_executor_pkg)                │
│                                                          │
│  ActionServer: /action_executor/execute                  │
│  Subscribes:  /object_pose/predicted (via PoseManager)   │
│  ActionClient:/execute_pose (→ Piper arm)                │
│  Publisher:   /gripper (std_msgs/Bool)                   │
│  TF Listener: base_link ↔ right_arm_flange_link          │
│                                                          │
│  For each act in acts[]:                                 │
│    "moveTo"  → execute_move_to()                         │
│    "grip"    → execute_grip()                            │
│    "release" → execute_release()                         │
│    unknown   → warn + skip                               │
│                                                          │
│  Fail-fast: 任一 action 失败即 abort                     │
│  Cancel:     不支持 (CancelResponse.REJECT)              │
└──────────────┬─────────────────┬─────────────────────────┘
               │                 │
    /execute_pose (Action) ─┐    │ /gripper (Bool)
               │            │    │
               ▼            ▼    ▼
┌──────────────────────────────────────────────────────────┐
│  PiperControlNode (piper_control_pkg)                    │
│  ActionServer: /execute_pose → Piper SDK (CAN bus)       │
│  Subscriber:   /gripper (Bool → 夹爪开关)                 │
│  TF Broadcaster: base_link → right_arm_flange_link       │
│  Publisher:    piper/joint_states, piper/end_pose         │
└──────────────────────────────────────────────────────────┘
```

---

## 2. 三种 Action 详细流程

### 2.1 moveTo — 视觉伺服移动到物体上方

**目标：** 将 TCP (`right_arm_flange_link`) 移动到目标物体上方悬停位置，支持物体移动时的动态追踪。

**控制参数：**

| 参数 | 默认值 | 作用 |
|------|--------|------|
| `move_to_z_offset` | `0.12` m | 目标高度 = 物体Z + 此偏移 |
| `move_to_x_offset` | `-0.05` m | 目标X = 物体X + 此偏移 |
| `move_to_y_offset` | `0.02` m | 目标Y = 物体Y + 此偏移 |
| `move_to_tracking_timeout_sec` | `8.0` s | 总追踪超时 |
| `move_to_replan_pos_thresh` | `0.04` m | 物体位移超此值则重规划 |
| `move_to_poll_sec` | `0.10` s | 追踪循环轮询间隔 |
| `move_to_lock_xy_thresh` | `0.08` m | XY到此距离内锁定物体 |
| `move_to_lock_z_margin` | `0.10` m | Z到此范围内锁定物体 |
| `move_to_pose_jump_reject` | `0.08` m | 位姿跳变超过此值则拒绝（use_predicted_pose=false时） |
| `move_to_final_hover_timeout_sec` | `6.0` s | 最终锁定移动的超时 |
| `pose_wait_timeout_sec` | `3.0` s | 等待物体位姿可用的超时 |
| `pose_wait_poll_sec` | `0.1` s | 等待位姿的轮询间隔 |
| `use_predicted_pose` | `True` | True=用KF预测位姿(任意新鲜位姿都接受)；False=用原始位姿(需连续校验) |
| `ee_down_orientation` | `[0.500, 0.691, 0.433, 0.291]` (UR5) 或 `[0.000, 0.999, -0.008, 0.053]` (Piper) | 末端"朝下"的姿态四元数 |

**流程图：**

```
设 deadline = now + move_to_tracking_timeout_sec

LOOP while now < deadline:
  ├─ [1] 获取物体在 base_link 下的最新位姿
  │      (_get_object_pose_in_base → PoseManager.wait_for_pose)
  │      ├─ use_predicted_pose=True:  接受任意非零位姿作为 last_valid_pose
  │      └─ use_predicted_pose=False: 连续两帧差 > move_to_pose_jump_reject 则拒绝
  │
  ├─ [2] 无有效位姿 → sleep(poll_sec) → continue
  │
  ├─ [3] 获取当前 EE 位姿 (TF: base_link → right_arm_flange_link)
  │      计算 xy_dist = distance_xy(ee_xy, obj_xy)
  │      判断 near_z = (ee_z <= obj_z + move_to_lock_z_margin)
  │
  ├─ [4] IF (xy_dist < move_to_lock_xy_thresh) OR near_z:
  │      → 锁定: 将当前位姿存入 node._locked_object_poses[object_name]
  │      → 取消正在进行的运动 goal
  │      → 构建最终悬停位姿 (_build_move_to_hover_pose)
  │      → 阻塞调用 call_execute_pose_action(timeout=move_to_final_hover_timeout_sec)
  │      → RETURN 成功/失败
  │
  ├─ [5] ELSE (远场追踪):
  │      → 构建期望悬停位姿 (last_valid_pose + offsets)
  │      → 如无活跃运动: 非阻塞发送 goal
  │      → 如有活跃运动:
  │         - 物体位移 > move_to_replan_pos_thresh: 取消旧goal, 发新goal
  │         - 旧goal刚好完成(success): 发新goal
  │         - 旧goal失败: RETURN False
  │
  └─ [6] sleep(poll_sec) → 回到 [1]

LOOP 结束 (超时): 取消活跃运动, RETURN False
```

**关键 helper: `_build_move_to_hover_pose(obj_pose)`**
```
frame_id  = "base_link"
x         = obj_pose.x + move_to_x_offset
y         = obj_pose.y + move_to_y_offset
z         = obj_pose.z + move_to_z_offset
orientation = ee_down_orientation (四元数参数)
```

**远端锁定与 grip 对接：** 锁定后 `_locked_object_poses` 字典会存储物体位姿。`grip` 动作优先读取此锁定位姿来下探抓取。

---

### 2.2 grip — 抓取物体

**目标：** 张开夹爪 → 下探到物体高度 → 闭合夹爪 → 随机上抬。

**控制参数：**

| 参数 | 默认值 | 作用 |
|------|--------|------|
| `gripper_cmd_delay_sec` | `1.0` s | 发送夹爪指令后的等待时间 |
| `action_timeout_sec` | `20.0` s | 每次 /execute_pose 调用的超时 |

**硬编码值（未参数化）：**

| 值 | 位置 | 含义 |
|----|------|------|
| `0.16` | `atomic_actions.py:636` | **TCP到夹爪中心的Z向距离**。物体位姿给出物体中心，TCP要比物体高0.16m才能使夹爪中心对准物体 |
| `0.14` | `atomic_actions.py:638` | 电子围栏最低高度，防止机械臂撞地 |

```
src/action_executor_pkg/action_executor_pkg/executors/atomic_actions.py

636: target_pose.pose.position.z = float(pose_stamped.pose.position.z) - 0.16
638: if target_pose.pose.position.z < 0.14:
639:     target_pose.pose.position.z = 0.14
```

> **注意：** `action_executor_node.py:41` 声明了 `move_to_grip_z_offset` 参数（默认 `-0.05`），但 **未被使用**。这是一个残留/未完成的参数化尝试。

**流程图：**

```
[1] 张开夹爪
    publish /gripper ← Bool(data=False)
    sleep(gripper_cmd_delay_sec)

[2] 获取目标位姿
    try:  node._locked_object_poses.pop(object_name)   ← moveTo 锁定的位姿
    fallback: _get_object_pose_in_base(object_name)    ← 实时查询 PoseManager
    如果都失败 → RETURN False

[3] 构建下探位姿
    x, y = object_pose.x, object_pose.y
    z = object_pose.z - 0.16                ← TCP-夹爪中心距离
    if z < 0.14: z = 0.14                  ← 电子围栏
    orientation = 当前 EE 位姿（TF: base_link → right_arm_flange_link）
    fallback orientation = ee_down_orientation

[4] 执行下探
    call_execute_pose_action(target_pose)
    如果失败 → RETURN False

[5] 闭合夹爪
    publish /gripper ← Bool(data=True)
    sleep(gripper_cmd_delay_sec)

[6] 随机抬升
    lift_dist = random.uniform(0.05, 0.10)
    获取当前 EE 位姿 (TF: base_link → right_arm_flange_link)
    lift_pose = current_pose, z + lift_dist
    call_execute_pose_action(lift_pose)

[7] RETURN True
```

---

### 2.3 release — 释放物体

**目标：** 张开夹爪 → 随机上抬。

**控制参数：**

| 参数 | 默认值 | 作用 |
|------|--------|------|
| `gripper_cmd_delay_sec` | `1.0` s | 发送夹爪指令后的等待时间 |
| `action_timeout_sec` | `20.0` s | /execute_pose 调用超时 |

**流程图：**

```
[1] 张开夹爪
    publish /gripper ← Bool(data=False)
    sleep(gripper_cmd_delay_sec)

[2] 随机抬升
    lift_dist = random.uniform(0.05, 0.10)
    获取当前 EE 位姿 (TF: base_link → right_arm_flange_link)
    lift_pose = current_xy, current_z + lift_dist, current_orientation
    call_execute_pose_action(lift_pose)

[3] RETURN True (机械臂保持在抬升位置，不返回硬编码位姿)
```

---

## 3. 全量参数汇总

### 3.1 action_executor_node 参数

| # | 参数名 | 类型 | 默认值 | 作用 |
|---|--------|------|--------|------|
| 1 | `move_to_z_offset` | double | `0.12` | moveTo 悬停目标Z偏移 (高于物体) |
| 2 | `move_to_x_offset` | double | `-0.05` | moveTo 悬停目标X偏移 |
| 3 | `move_to_y_offset` | double | `0.02` | moveTo 悬停目标Y偏移 |
| 4 | `move_to_grip_z_offset` | double | `-0.05` | **已声明，未使用**（硬编码 `-0.16` 替代） |
| 5 | `ee_down_orientation_x` | double | `0.500` | EE朝下四元数X (UR5默认) |
| 6 | `ee_down_orientation_y` | double | `0.691` | EE朝下四元数Y (UR5默认) |
| 7 | `ee_down_orientation_z` | double | `0.433` | EE朝下四元数Z (UR5默认) |
| 8 | `ee_down_orientation_w` | double | `0.291` | EE朝下四元数W (UR5默认) |
| 9 | `move_to_tracking_timeout_sec` | double | `8.0` | moveTo 视觉追踪总超时 |
| 10 | `move_to_replan_pos_thresh` | double | `0.04` | 物体位移重规划阈值 (m) |
| 11 | `move_to_poll_sec` | double | `0.10` | 追踪循环轮询间隔 (s) |
| 12 | `move_to_lock_xy_thresh` | double | `0.08` | 近场XY锁定距离 (m) |
| 13 | `move_to_lock_z_margin` | double | `0.10` | Z轴锁定余量 (m) |
| 14 | `move_to_pose_jump_reject` | double | `0.08` | 位姿跳变拒绝阈值 (m) |
| 15 | `move_to_final_hover_timeout_sec` | double | `6.0` | 最终悬停超时 (s) |
| 16 | `action_timeout_sec` | double | `20.0` | 通用 /execute_pose 超时 |
| 17 | `pose_timeout_sec` | double | `2.0` | 位姿缓存过期时间 (s) |
| 18 | `pose_wait_timeout_sec` | double | `3.0` | 等待物体位姿最大时间 (s) |
| 19 | `pose_wait_poll_sec` | double | `0.1` | 等待位姿轮询间隔 (s) |
| 20 | `gripper_cmd_delay_sec` | double | `1.0` | 夹爪指令后等待 (s) |
| 21 | `pose_topic` | string | `/object_pose/predicted` | PoseManager 订阅的话题 |
| 22 | `pose_topic_fallback` | string | `/object_pose/target` | **已声明，未使用** |
| 23 | `use_predicted_pose` | bool | `True` | True=接受任意KF预测位姿；False=原始位姿+连续校验 |
| 24 | `tf_wait_timeout_sec` | double | `6.0` | 已弃用 |
| 25 | `tf_wait_poll_sec` | double | `0.1` | 已弃用 |

### 3.2 piper_control_node 参数

| # | 参数名 | 类型 | 默认值 | 作用 |
|---|--------|------|--------|------|
| 1 | `can_port` | string | `can0` | CAN 总线接口 |
| 2 | `auto_enable` | bool | `True` | 启动时自动使能臂 |
| 3 | `base_frame` | string | `base_link` | 基座 TF 帧名 |
| 4 | `ee_frame` | string | `right_arm_flange_link` | 末端 TF 帧名 |
| 5 | `move_speed_rate` | int | `50` | 速度百分比 (0-100) |
| 6 | `move_mode` | int | `0` | 0=POSITION, 1=JOINT, 2=LINEAR |
| 7 | `pose_tolerance_xy` | double | `0.01` | XY 到位容差 (m) |
| 8 | `pose_tolerance_z` | double | `0.01` | Z 到位容差 (m) |
| 9 | `pose_tolerance_rpy` | double | `0.05` | RPY 到位容差 (rad) |
| 10 | `pose_timeout` | double | `10.0` | 单次运动超时 (s) |
| 11 | `pose_poll_interval` | double | `0.05` | 运动状态轮询间隔 (s) |
| 12 | `gripper_open_pos` | double | `0.05` | 夹爪张开位置 (m) |
| 13 | `gripper_close_pos` | double | `0.01` | 夹爪闭合位置 (m) |
| 14 | `gripper_effort` | double | `1.0` | 夹爪力控 (N/m) |

### 3.3 robotiq_2f140_node 参数 (备选夹爪)

| # | 参数名 | 类型 | 默认值 | 作用 |
|---|--------|------|--------|------|
| 1 | `serial_port` | string | `/dev/ttyUSB0` | 串口设备 |
| 2 | `baudrate` | int | `115200` | 波特率 |
| 3 | `slave_address` | int | `9` | Modbus 从站地址 |
| 4 | `speed` | int | `128` | 夹爪速度 (0-255) |
| 5 | `force` | int | `128` | 夹爪力 (0-255) |
| 6 | `grip_position` | int | `200` | 夹紧位置 (0-255) |

---

## 4. 全量通信接口总表

### 4.1 Topics

| Topic | 消息类型 | Publisher | Subscriber | 说明 |
|-------|---------|-----------|------------|------|
| `/camera/color/image_raw` | `sensor_msgs/Image` | Azure Kinect | VlmRobotNode | VLM 输入图像 |
| `/object_pose/predicted` | `magpie_interfaces/ObjectPoseArray` | kalman_predictor | PoseManager (in ActionExecutor) | Kalman 预测的3D位姿 |
| `/object_pose/target` | `magpie_interfaces/ObjectPoseArray` | object_pose_node | PoseManager (fallback) | 原始3D位姿 |
| `/gripper` | `std_msgs/Bool` | ActionExecutorNode | PiperControlNode (或 Robotiq2F140Node) | True=闭合, False=张开 |
| `/preset_pose` | `std_msgs/String` | VlmRobotNode | (未指定) | 预设位姿触发 (如 "grasp_pose") |
| `/vlm/debug_image` | `sensor_msgs/Image` | VlmRobotNode | RViz (debug) | 标注后的调试图像 |
| `piper/joint_states` | `sensor_msgs/JointState` | PiperControlNode | 监控 | 关节状态 |
| `piper/end_pose` | `geometry_msgs/PoseStamped` | PiperControlNode | 监控 | 末端位姿 |
| `/gripper_status` | `std_msgs/String` | Robotiq2F140Node | 监控 | 夹爪状态信息 |

### 4.2 Actions

| Action | 类型 | Server | Client | 说明 |
|--------|------|--------|--------|------|
| `/action_executor/execute` | `magpie_interfaces/ExecuteTaskSequence` | ActionExecutorNode | VlmRobotNode | VLM任务JSON → 动作序列执行 |
| `/execute_pose` | `magpie_interfaces/ExecutePose` | PiperControlNode | ActionExecutorNode | 发送单个目标位姿给机械臂 |

### 4.3 Services

| Service | 类型 | Server | Client | 说明 |
|---------|------|--------|--------|------|
| `/vlm/task_command` | `magpie_interfaces/VlmCommand` | VlmRobotNode | terminal_vlm.py | 文本指令 → VLM JSON 结果 |
| `/tracking/start` | `magpie_interfaces/StartTracking` | local_tracking_node | VlmRobotNode | 启动 CSRT 追踪 |
| `/tracking/stop` | `magpie_interfaces/StopTracking` | local_tracking_node | VlmRobotNode | 停止追踪 |
| `/go_home` | `std_srvs/Trigger` | PiperControlNode | 外部 | 机械臂回零 |

### 4.4 TF 帧

| 父帧 | 子帧 | 来源 | 说明 |
|------|------|------|------|
| `base_link` | `right_arm_flange_link` | PiperControlNode 动态广播 (20Hz) | 末端执行器位姿，用于 EE 位置查询和运动控制 |
| `tool0` | `right_arm_flange_link` | 静态 TF (identity) | 仅 UR5 setup 使用，等效同一个帧 |
| `base_link` | `camera_base` | 外参标定 | 物体位姿转换到 base_link 时使用 |

---

## 5. 关键硬编码值

这些值**不是** ROS 参数，直接写在源码中。如需修改必须改代码。

| 值 | 文件 | 行号 | 含义 |
|----|------|------|------|
| `0.16` | `atomic_actions.py` | 636 | **TCP → 夹爪中心Z向距离**。grip时从物体Z减去此值得到目标Z |
| `0.14` | `atomic_actions.py` | 638 | grip 电子围栏最低Z，防止撞地 |
| `0.05 ↔ 0.10` | `atomic_actions.py` | 687, 574 | grip/release 后随机抬升范围 (m) |
| `2` (秒) | `action_executor_node.py` | 233 | 开始执行动作序列前的延迟 |

### 5.1 TCP→夹爪中心距离 (0.16m) 的物理依据

Piper URDF (`piper_description.urdf`)：
```
link6 (法兰) → gripper_base (关节基座):  xyz="0 0 0"
gripper_base → joint7 (手指关节原点):   xyz="0 0 0.1358"
手指指尖几何体长度:                      ≈ 0.02 ~ 0.03m
─────────────────────────────────────
合计:                                    ≈ 0.16m
```

---

## 6. /execute_pose Action 详解

### 6.1 接口定义 (`magpie_interfaces/action/ExecutePose.action`)

```
# Goal
geometry_msgs/PoseStamped target_pose
---
# Result
bool success
string error_message
---
# Feedback (Piper 节点不实际填充)
geometry_msgs/PoseStamped current_pose
float64 progress
float64 time_remaining
```

### 6.2 PiperControlNode 中的执行流程

```
[1] 收到 ExecutePose.Goal.target_pose
[2] 转换 ROS Pose (meters/radians) → Piper SDK 单位 (0.001mm / millidegrees)
    使用 scipy.spatial.transform.Rotation 做欧拉角转换
[3] 调用 piper.MotionCtrl_2(ctrl_mode=0x01, move_mode, speed_rate)
    调用 piper.EndPoseCtrl(x, y, z, rx, ry, rz)
[4] 轮询 arm_status.motion_status:
    - 等待最高 3s 使 motion_status 从 0→1 (开始运动)
    - 等待 motion_status 回到 0 (到达目标)
    - 总超时 = pose_timeout (默认 10s)
[5] 超时时调用 MotionCtrl_1(emergency_stop=0, track_ctrl=3) 取消轨迹
[6] 返回 ExecutePose.Result(success=True/False)
```

### 6.3 ActionExecutor 中的调用方式

**同步调用** (`call_execute_pose_action`) — grip / release / 最终hover:
```
[1] 等待 /execute_pose action server 在线 (5s超时)
[2] 构建 goal (stamp=0, frame_id=target_pose.frame_id 或 "base_link")
[3] send_goal_async → 等待 goal accepted (5s)
[4] _wait_future_done(结果, timeout=action_timeout_sec)  ← 不用 spin，防止死锁
[5] 超时则 cancel_goal_async
[6] 返回 result.success
```

**非阻塞调用** (`_send_execute_pose_goal_nonblocking`) — moveTo 远场追踪:
```
[1] 等待 server (5s)
[2] send_goal_async
[3] 等待 accepted (5s)
[4] 返回 {goal_handle, result_future, target_pose} 字典
[5] 调用方自行轮询 result_future.done()
```

---

## 7. ObjectPoseManager 详解

**文件：** `src/action_executor_pkg/action_executor_pkg/object_pose_manager.py`

```
订阅:  ObjectPoseArray (话题可配，默认 /object_pose/predicted)
内部:  dict[object_name → (pose, frame_id, source_stamp, recv_time)]

关键方法:
  get_pose(name)       → PoseStamped 或 None (如过期)
  wait_for_pose(name, timeout, poll) → PoseStamped 或 None (轮询阻塞)
  has_pose(name)       → bool
  get_all_objects()    → list[str]
  clear_cache()
```

位姿过期逻辑：`now - recv_time > pose_timeout_sec` (默认 2.0s) 时删除。

---

## 8. 夹爪控制 /gripper 详解

### 8.1 消息格式

`std_msgs/Bool`，发布到话题 `/gripper`：
- **`True`** → 闭合 / 抓取
- **`False`** → 张开 / 释放

### 8.2 Piper 内置夹爪 (PiperControlNode)

```
收到 True:  移动到 gripper_close_pos (默认 0.01m)，力控件 gripper_effort
收到 False: 移动到 gripper_open_pos (默认 0.05m)
```

### 8.3 Robotiq 2F-140 独立夹爪 (备选)

```
收到 True:  gripper.grip(position=200, speed=128, force=128)
            → Modbus RTU FC16 写寄存器
收到 False: gripper.release(speed=128, force=128)
            → 发送 position=0 (全开)
通信:     RS-485/Modbus RTU, 115200 baud, slave=9
```

> **当前 full_pipeline_piper.launch.py 只启动 piper_control_node**，不启动 robotiq_2f140_node。

---

## 9. VLM 任务 JSON 格式

```json
{
  "say": "语音播报内容",
  "task": "任务描述",
  "acts": [
    ["moveTo", "red_cup"],
    ["grip", "red_cup"],
    ["release"]
  ],
  "objs": {
    "red_cup": [248, 497, 383, 912]
  }
}
```

- `acts`: 二维数组 `[[action_type, object_name], ...]`，按序执行
- `objs`: 物体名 → `[x1, y1, x2, y2]` 归一化到 `[0, 1000]` 的 bbox（给追踪节点用）
- 支持的 action_type: `moveTo`, `grip`, `release`（`moveOut`, `clean`, `handOver` 尚未实现）

### 执行调度逻辑

```
FOR each [action_type, object_name] in acts[]:
    SWITCH action_type:
        CASE "moveTo":  execute_move_to(object_name)
        CASE "grip":    execute_grip(object_name)
        CASE "release": execute_release()
        DEFAULT:        warn + skip
    IF any action fails → abort entire sequence (fail-fast)
```

---

## 10. 典型执行时序（以 "拿起红杯子" 为例）

```
acts = [["moveTo", "red_cup"], ["grip", "red_cup"]]

T+0.0   ActionExecutor 收到 task_json
T+2.0   解析延迟结束 (time.sleep(2))

──────── moveTo ─────────────────────────────────────
T+2.0   moveTo 开始
T+2.0   PoseManager.wait_for_pose("red_cup") → 获取物体3D坐标
T+2.0   循环: 查询位姿 → 判断远近场 → 非阻塞发 /execute_pose → 重规划
        ...物体接近中...
T+N     xy_dist < 0.08m: 锁定位姿 → 发送最终悬停位姿
T+N+K   /execute_pose 完成 → execute_move_to 返回 True

──────── grip ─────────────────────────────────────
T+N+K   发布 /gripper=False (张开)
T+N+K+1 sleep(1.0)
T+N+K+1 从 _locked_object_poses 取出锁定位姿
        目标Z = 物体Z - 0.16 → 电子围栏限制 ≥ 0.14
        获取当前 EE 姿态 → 构建目标位姿
T+N+K+1 调用 /execute_pose (下探) → 等待完成
T+N+K+2 发布 /gripper=True (闭合)
T+N+K+3 获取当前 EE 位姿 → Z + random(0.05, 0.10) → /execute_pose (抬升)
T+N+K+4 execute_grip 返回 True

──────── 完成 ─────────────────────────────────────
Action 返回 result(success=True, actions_executed=2)
```

---

## 11. 已知限制与注意事项

| 问题 | 详情 |
|------|------|
| **不支持 Cancel** | 用户无法中断正在执行的动作序列 |
| **硬编码 grip 下探深度** | `-0.16` 和 `0.14` 写死在代码中，换夹爪/机械臂需改代码 |
| **随机抬升高度** | grip/release 后 `random(0.05, 0.10)` 抬升，不做碰撞检测 |
| **moveOut/clean/handOver 未实现** | VLM 可能输出这些动作但会被 skip |
| **VLM→ActionExecutor 发送延迟** | `_call_action_executor_async` 中先 sleep(0.5) 才检查 ActionServer |
| **Piper 不支持 Feedback** | `/execute_pose` 的 Feedback 字段定义存在但不填充 |
| **无碰撞检测** | 所有路径规划依赖外部 MoveIt，本层不做碰撞检测 |
| **静态 TF tool0→right_arm_flange_link** | 仅为 identity，Piper 用动态 TF 替代 |

---

## 12. 关键源文件索引

| 文件 | 内容 |
|------|------|
| `src/action_executor_pkg/action_executor_pkg/action_executor_node.py` | ActionExecutorNode 主节点，参数声明，执行调度 |
| `src/action_executor_pkg/action_executor_pkg/executors/atomic_actions.py` | execute_move_to, execute_grip, execute_release 实现 |
| `src/action_executor_pkg/action_executor_pkg/object_pose_manager.py` | ObjectPoseManager，位姿缓存与查询 |
| `src/vlm_engine_pkg/vlm_engine_pkg/magpie_inference.py` | VlmRobotNode，VLM 推理 + Action 调用 |
| `src/vlm_engine_pkg/vlm_engine_pkg/vlm_core/prompt.py` | VLM 系统提示词 (MAGPIE_PROMPT) |
| `src/piper_control_pkg/piper_control_pkg/piper_control_node.py` | PiperControlNode，底层运动执行 |
| `src/gripper_pkg/gripper_pkg/robotiq_2f140_node.py` | Robotiq 夹爪控制 (备选) |
| `src/magpie_interfaces/action/ExecuteTaskSequence.action` | 顶层 Action 接口定义 |
| `src/magpie_interfaces/action/ExecutePose.action` | 底层 Action 接口定义 |
| `src/magpie_interfaces/srv/VlmCommand.srv` | VLM 服务接口定义 |
| `src/bringup/launch/full_pipeline_piper.launch.py` | Piper 全流程 launch 文件 |
