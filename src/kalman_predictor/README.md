# kalman_predictor — 物体 3D 位姿 Kalman 滤波 + 前馈预测

对 `/object_pose/target` 中每个物体做 6 维恒定速度 Kalman 滤波，平滑抖动，并按预测档位外推位姿补偿系统延迟。

## 解决什么问题

传送带场景下，从相机拍到物体到机械臂真正开始运动，中间有 100-250ms 的系统延迟。物体在此期间仍在移动，CSRT 追踪输出的是"上一帧的位置"，导致吸盘落在箱子后方。

本节点先对位置做 Kalman 滤波平滑噪声，再根据物体当前速度 + 设定的预测档位，**把位姿往前推一段提前量**，让机械臂去"物体下一瞬会到的位置"。

同时检测追踪跳变（CSRT 丢帧后乱跟或 VLM 重检测导致 bbox 跳变），位姿跳变超过阈值自动重启滤波器，防止"假测量"污染速度估计。

## 什么时候用

- 传送带等速运动场景（匀速模型应用）
- 物体平放，高度不变（Z 轴速度固定为 0）
- 需要补偿系统延迟时设置 `predict_mode = "hybrid" / "auto"`
- 仅需平滑去噪、不需要预测时设置 `predict_mode = "none"`

## 状态机

每个物体内部维护一个状态机：

```
DETECTING (帧数 < 10)
  速度未收敛，输出纯平滑位姿，不叠加预测提前量。
  防止前 10 帧速度估计不准导致预测乱飞。

TRACKING (帧数 >= 10, 正常收到观测)
  速度已收敛，按 predict_mode 输出前馈预测位姿。

TMP_LOST (帧数 >= 10, 暂时丢帧)
  无观测输入，用最后已知速度 + 匀速模型外推。
  扛到 lost_timeout_sec 后转入 REMOVED。

REMOVED
  持续丢失超过 lost_timeout_sec，删除滤波器，清理缓存。
```

## 话题

| 方向 | 话题 | 类型 |
|------|------|------|
| 订阅 | `/object_pose/target` | `ObjectPoseArray` |
| 发布 | `/object_pose/predicted` | `ObjectPoseArray` |

## 预测模式

| 模式 | 含义 | 适用场景 |
|------|------|----------|
| `none` | 不预测，仅滤波平滑 | 静止物体，或只想要去噪 |
| `manual` | 固定提前量 = `manual_predict_time` 秒 | 已知固定系统延迟且手动测好了值 |
| `auto` | 提前量 = 两次 predict 之间的实际 dt | 系统延迟主要来自消息到达间隔 |
| `hybrid` | 提前量 = `manual_predict_time` + `system_delay` | **推荐默认**，补偿未知系统延迟 + 已知固定延迟 |

默认 `hybrid`，`manual_predict_time = 0.1s`。一般先设 `hybrid`，上真机测出实际延迟后再根据效果微调。

## 启动

```bash
# 方式 1: launch 文件（推荐，从 YAML 加载参数）
ros2 launch kalman_predictor kalman_predictor.launch.py

# 方式 2: 直接 ros2 run + 命令行传参
ros2 run kalman_predictor kalman_predictor_node \
  --ros-args -p predict_mode:=hybrid -p manual_predict_time:=0.1
```

## 参数

所有参数支持运行时通过 `rqt_reconfigure` 或 `ros2 param set` 热更新，无需重启节点。

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `predict_mode` | `hybrid` | 预测档位：`none` / `manual` / `auto` / `hybrid` |
| `manual_predict_time` | 0.1 | 手动设定前馈时间 (s) |
| `lost_timeout_sec` | 0.5 | 物体丢失判定阈值 (s)，超时删除滤波器 |
| `publish_rate` | 30.0 | 输出话题发布频率 (Hz) |
| `q_pos` | 0.001 | 位置过程噪声标准差 (m)，越小轨迹越平滑 |
| `q_vel` | 0.1 | 速度过程噪声标准差 (m/s)，越大速度估计越灵活 |
| `r_xyz` | 0.005 | 测量噪声标准差 (m)，越大越不信任原始观测 |
| `max_jump_dist` | 0.15 | 跳变阻断阈值 (m)，相邻帧位差距超此值则重启滤波器 |

## 接入Magpie主链路

插入在 `object_pose_pkg` 和 `action_executor_pkg` 之间：

```bash
# 1. 启动原有链路
ros2 launch orbbec_camera gemini2.launch.py
ros2 run ur_rtde_control_pkg ur_rtde_controller_node
ros2 run vlm_engine_pkg vlm_engine
ros2 run tracking_pkg local_tracking_node
ros2 run object_pose_pkg object_pose_node

# 2. 插入预测节点
ros2 launch kalman_predictor kalman_predictor.launch.py

# 3. 动作执行：predicted（预测位姿）→ 构建目标，raw（原始位姿）→ 距离判断
ros2 run action_executor_pkg action_executor_node \
  --ros-args -p pose_topic:=/object_pose/predicted \
              -p state_pose_topic:=/object_pose/target
```

**为什么需要两个话题**：`/object_pose/predicted`（预测位姿）给 moveTo 构建运动目标，用提前量补偿延迟；`/object_pose/target`（原始位姿）给远/近场距离判断，用真实测量防止"预测值超前误判已到位"。

## 调参指南

### 先测系统延迟

录一段传送带运行的 rosbag，对比 `/object_pose/target` 和 `/object_pose/predicted` 的时间曲线，确定实际延迟。

### 再调噪声参数

| 现象 | 调法 |
|------|------|
| 预测位姿抖动严重 | 减小 `q_vel`（让速度变化更平滑）或增大 `r_xyz`（更不信任观测） |
| 预测位姿跟不上真实运动 | 增大 `q_vel`（速度响应更快）或减小 `r_xyz`（更信任观测） |
| 轨迹过于平滑但偏离真实 | 减小 `r_xyz` |
| 速度收敛太慢 | 增大 `q_vel` |

### 选择合适的预测模式

| 场景 | 推荐模式 |
|------|----------|
| 传送带速度已知 + 恒定 | `manual`，手动设好提前量 |
| 传送带速度未知 / 可变 | `hybrid`，手动基础 + 自动适配 |
| ROS 消息到达频率稳定 | `auto`，完全自动 |
| 静止物体 / 仅需去噪 | `none`，纯滤波无预测 |

## 文件结构

```
kalman_predictor/
├── kalman_predictor/
│   ├── kalman3D.py              ← 6 维 CV Kalman 滤波器 + 状态机 + 前馈预测
│   └── kalman_predictor_node.py ← ROS 2 节点（双时间戳、跳变阻断、热更新）
├── config/
│   └── kalman_predictor.yaml    ← 参数文件
├── launch/
│   └── kalman_predictor.launch.py
├── package.xml
├── setup.py
├── setup.cfg
└── README.md
```
