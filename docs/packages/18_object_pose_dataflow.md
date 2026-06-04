# object_pose 完整数据流——从哪里来，到哪里去

> 目的：理清 `/object_pose/target` 的上下游全链路，用于在此插入 `kalman_predictor` 节点。

---

## 一、全链路概览

```
                       相机
                        │
          ┌─────────────┼─────────────┐
          ▼              ▼              ▼
  /color/image_raw  /depth/image_raw  /depth/camera_info
          │              │              │
          ▼              │              │
     vlm_engine ─────────┤              │
     (检测物体,          │              │
      输出 2D bbox)      │              │
          │              │              │
          ▼              │              │
  /tracking/start 调用   │              │
          │              │              │
          ▼              │              │
     tracking_pkg         │              │
     (CSRT 持续追踪)      │              │
          │              │              │
          ▼              │              │
  /tracking/result       │              │
  (TrackingResult:       │              │
   object_name, bbox)    │              │
          │              │              │
          └──────────────┼──────────────┘
                         │
                         ▼           时间同步
          ┌─────────────────────────────┐
          │      object_pose_pkg        │
          │                             │
          │  1. bbox 中心 (u,v)          │
          │  2. 深度图取 30% 分位数      │
          │  3. 反投影 → 相机系 XYZ      │
          │  4. TF 变换 → base_link    │
          │  5. 一阶低通滤波            │
          │  6. 组装 ObjectPose        │
          │                             │
          └──────────────┬──────────────┘
                         │
                         ▼
              /object_pose/target
              (ObjectPoseArray)
              frame_id: base_link
              位置: 米，XYZ
              朝向: (0,0,0,1) 固定
                         │
                    ┌────┴────┐
                    │         │
                    ▼         │
          ┌────────────────┐  │
          │  kalman_predictor│  │ ← 【你要新加的】
          │  (预测 ahead)    │  │
          └───────┬────────┘  │
                  │            │
                  ▼            │
    /object_pose/predicted     │
    (预测后的 3D 位置)          │
                  │            │
                  ▼            ▼
          ┌─────────────────────────┐
          │   action_executor_pkg    │
          │                         │
          │  moveTo:     远场跟踪    │
          │   目标位姿 ← predicted  │
          │   状态判断 ← raw        │
          │                         │
          │  grip:       近场锁定    │
          │   锁定位姿 ← raw        │
          │   下探 + 闭合           │
          └──────────────┬──────────┘
                         │
                         ▼
               /execute_pose (Action)
                         │
                         ▼
              piper_control / ruckig
                         │
                         ▼
                      机械臂
```

---

## 二、object_pose_pkg 内部处理流程

`ObjectPoseNode._on_sync_data()` 是核心回调，每收到一对同步的 `TrackingResult` + `深度图` 执行一次：

```
输入:
  tracking_msg (TrackingResult)    深度图 (Image)
    ├─ bbox.center (u,v)           ├─ 编码: 16UC1 或 32FC1
    ├─ bbox.size_x, size_y        └─ frame_id: camera_color_optical_frame
    ├─ object_name
    └─ tracking_success

处理:
  if not tracking_success → return  ← 跟踪丢失直接放弃

  ① get_depth_in_bbox(...)
     → 在 bbox 中心 ROI 取深度值（30% 分位数, 抗噪）
     → depth_m ≤ 0 → return

  ② deproject_to_3d(u, v, depth_m, fx, fy, cx, cy)
     → X_cam = (u-cx)*depth_m/fx
     → Y_cam = (v-cy)*depth_m/fy
     → Z_cam = depth_m

  ③ _transform_point_to_base(X_cam, Y_cam, Z_cam, camera_frame)
     → tf_buffer.transform(camera_frame → base_link, 0.1s timeout)
     → pos_base = (x, y, z) in base_link

  ④ update_object_cache(object_name, pos_base, alpha=0.3)
     → 一阶低通滤波: smoothed = α*pos_now + (1-α)*pos_prev

  ⑤ 组装 ObjectPose
     → 位置 = smoothed xyz
     → 朝向 = (0,0,0,1) 固定

  ⑥ 组装 ObjectPoseArray（所有已缓存的物体）
     → 先 prune_timeout() 剔除超时的
     → 发布到 /object_pose/target
```

---

## 三、话题与包的对应关系

```
发布者（包/话题）                    订阅者（包/话题）
─────────────────────────────────────────────────────────────
相机驱动
  │ /camera/color/image_raw  ──→  vlm_engine_pkg
  │                          ──→  tracking_pkg
  │ /camera/depth/image_raw  ──→  object_pose_pkg
  │ /camera/depth/camera_info──→  object_pose_pkg

vlm_engine_pkg
  │ /tracking/start (Service) ──→  tracking_pkg (server)
  │ /action_executor/execute (Action)──→ action_executor_pkg (server)

tracking_pkg
  │ /tracking/result ─────────→  object_pose_pkg

object_pose_pkg
  │ /object_pose/target ──────→  kalman_predictor 【新增】
  │                            →  action_executor_pkg
  │ TF: base_link→object_name ─→  action_executor_pkg (TF 查询)

kalman_predictor 【新增】
  │ /object_pose/predicted ───→  action_executor_pkg

action_executor_pkg
  │ /execute_pose (Action) ───→  piper_control_pkg (server)
  │                            →  ruckig_pkg (server)
  │ /gripper (Bool) ──────────→  piper_control_pkg
```

---

## 四、kalman_predictor 插入后的数据流

```
/object_pose/target (raw, 原始 3D 位置)
        │
        ▼
┌───────────────────────────┐
│     kalman_predictor      │
│                           │
│  订阅回调:                 │
│    解析 ObjectPoseArray    │
│    按 object_name 匹配 KF  │
│    创建/更新/丢失/删除     │
│                           │
│  定时器回调 (30Hz):        │
│    predict + 软修正         │
│    + horizon 叠加          │
│                           │
│  发布:                     │
│    /object_pose/predicted  │
└───────────────────────────┘
        │
        ├──► 远场: 和 /object_pose/target 一起到 action_executor
        │         predicted → 构建目标位姿
        │         raw       → 远/近场距离判断
        │
        └──► 近场: action_executor 锁定 raw 最后一帧
                  不再用 predicted
```

---

## 五、`action_executor` 需要的小改动

让 `object_pose_manager` 同时订阅两个话题：

```python
# 改动前
self.pose_sub = self.create_subscription(
    ObjectPoseArray, '/object_pose/target', self._pose_callback, 10)

# 改动后
self.declare_parameter('pose_topic', '/object_pose/target')         # 构建目标用
self.declare_parameter('state_pose_topic', '/object_pose/target')   # 距离判断用
pose_topic = self.get_parameter('pose_topic').value
state_topic = self.get_parameter('state_pose_topic').value

self.pose_sub = self.create_subscription(
    ObjectPoseArray, pose_topic, self._pose_callback, 10)
self.state_sub = self.create_subscription(
    ObjectPoseArray, state_topic, self._state_callback, 10)
```

启动时：
```bash
ros2 run action_executor_pkg action_executor_node \
  --ros-args -p pose_topic:=/object_pose/predicted \
              -p state_pose_topic:=/object_pose/target
```

不传参数则行为完全不变——两个话题都指向同一个 `/object_pose/target`。

---

## 六、启动顺序（新增 kalman_predictor 后）

```bash
# 1. 相机
ros2 launch orbbec_camera gemini2.launch.py

# 2. 机械臂
ros2 run piper_control_pkg piper_control_node

# 3. VLM + 追踪 + 位姿（原有）
ros2 run vlm_engine_pkg vlm_engine
ros2 run tracking_pkg local_tracking_node
ros2 run object_pose_pkg object_pose_node

# 4. 【新增】预测器
ros2 run kalman_predictor kalman_predictor_node \
  --ros-args -p prediction_horizon_sec:=0.2 -p lost_timeout_sec:=0.5

# 5. 动作执行（指向预测话题）
ros2 run action_executor_pkg action_executor_node \
  --ros-args -p pose_topic:=/object_pose/predicted \
              -p state_pose_topic:=/object_pose/target

# 6. 测试
ros2 service call /vlm/task_command magpie_interfaces/srv/VlmCommand \
  "{command: '请找到画面中的红色箱子'}"
```
