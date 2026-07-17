# 开发变更日志

> 最近更新: 2026-07-10

---

## 2026-07-10 (下午) — 全局规划器双轴架构重构 + 多 Bug 修复

### 全局规划器双轴架构（axis_align.py 重写）

- **两种对齐概念严格分离**：`approach_axis_idx`（下探轴）和 `gripper_axis`（夹爪朝向轴）通过 YAML 参数显式定义，第三轴正交补全
- **`compute_approach_dir`** 替代旧的 `compute_approach_axis_v3`/`compute_approach_axis`：选物体最接近垂直的轴 + TCP→obj 投影决定方向符号，免疫 FP 四元数帧间翻转
- **`build_grip_pose`** 重写为双轴参数化：三个 EE 轴任意分配，右手系正交化 + yaw 180° 翻转
- **`grasp_from_bbox_projection`** 新增：桌面物体 bbox 8 顶点 → 投影到 approach 法平面 → 凸包 → 最短边方向，替代旧的轴投影近似
- **桌面物体垂直下探**：`is_on_table` 检测 → `approach_dir = [0,0,-1]`，抓取方向从凸包最短边取
- **跟踪阶段提前旋转 EE**：`_build_track_pose` 输出完整 6DoF，不在 GRIPPING 才突变姿态
- **Re-orthogonalize 修复**：cross product 顺序错误导致行列式 -1（镜像），已修正
- **RViz TCP 目标位姿可视化**：`debug_target_pose` 参数控制，橙色方块 + 红绿蓝三轴箭头

### 卡尔曼 TF 变换修复

- **Kalman 不再做 TF 查询**：输出 `frame_id = rgb_camera_link`（相机帧），避免 base_link 不存在时查询失败
- **规划器 `_get_obj_in_base_link`** 做二层兜底：读 frame_id，非 base_link 则自己做 TF 变换
- **PoseManager 新增 `get_dims()`、`get_frame()`**：缓存物体包围盒和坐标系信息

### 卡尔曼预热修复

- **从帧计数改为时间等待**：旧 `kalman_warmup_frames=10` 在 60Hz 下仅等 0.16 秒 → 改为 `1.5s` 时间等待，确保 Kalman 收敛后有真实数据再执行
- **`_warmup_done` 标志位**：防止 warmup complete 日志刷屏

### VLM 异步化

- **`command_callback` 移除 `time.sleep(2)` 和 `time.sleep(1)`**：消除 ROS service handler 阻塞
- **`_init_foundation_pose` → `_init_foundation_pose_async`**：去除 `rclpy.spin_until_future_complete(timeout_sec=120)` 阻塞，改为 `call_async` + `add_done_callback`，任务 JSON 在 FP init 完成后自动发送
- **多次 VLM 调用不阻塞**：`command_callback` 1-2 秒返回

### FP Coordinator / Cutie / Kalman 停服链路

- **FP coordinator 新增 `/foundation_pose/stop` 服务**：任务完成时清理所有 session（关 FP socket + reset Cutie）
- **规划器 `_stop_tracking` 新增 FP stop client**：任务正常结束时完整停服（tracking → kalman → object_pose → FP）
- **`_on_task` 用 `stop_tracking=False`**：新任务抢占时不停止 Kalman，保持底层管线运行
- **`fp_client._send_recv` 加 `_sock is None` 检查**：防止 stop 后残留 track_one 报错

### 原子动作修复

- **`_build_track_pose` 去掉抓取可行性判断**：`moveTo` 只做跟踪定位，不下探决策
- **`_step_gripping` phase 0 加可行性判断**：不可抓时 `_advance_act()` 跳过，不中止任务
- **GOHOME 不随意开夹爪**：判断最后动作是否 `grip`，若是则保持夹爪闭合
- **`moveOut` 动作支持**：VLM 返回的未知动作改为跳过继续，不中止
- **`is_on_table` → `approach_dir = [0,0,-1]`**：桌面物体垂直下探

### FoundationPose 抓取稳定性

- **FP track_one 用 Cutie 3D 位置补偿**：`init_pose[:3, 3]` 和 `result[:3, 3]` 用 `sess.cutie_last_pos` 覆盖，FP 只负责旋转跟踪，位置锚定在 Cutie 稳定质心上

### 受影响文件

- 重写：`axis_align.py`、`global_planner_node.py`
- 修改：`kalman_predictor_node.py`、`pose_manager.py`、`vlm_engine_pkg/magpie_inference.py`、`foundation_pose_coordinator.py`、`fp_client.py`
- 配置：`global_planner.yaml`（新增 `approach_axis_idx`、`debug_target_pose`，删除 `orientation_change_threshold`）
- 文档：新增 `docs/design/global_planner_dual_axis_refactor.md`

---

## 2026-07-10 (上午) — FP 预热等待机制

### FoundationPose Coordinator

- **预热 Ping 轮询**：`_init_callback` 中 register 前新增 `fp_warmup_ping_retries` 次 ping 轮询（默认 20 次，间隔 3 秒）
  - 用 2 秒超时的 `fp.ping()` 检测服务器就绪，避免服务器预热期间直接进入 5 分钟 register 超时
  - 日志带 `throttle_duration_sec` 限流，避免刷屏
  - 全部 ping 失败后跳过该物体而非卡死
- **新增参数**：
  - `fp_warmup_ping_retries`（默认 20）：预热 ping 最大尝试次数
  - `fp_warmup_ping_interval`（默认 3.0）：ping 间隔（秒）

### 受影响文件

- 修改：`foundation_pose_coordinator.py`、`foundation_pose.yaml`
- 文档：更新 `CLAUDE.md`（参数表、生命周期、已知问题）

---

## 2026-07-09 — FoundationPose 6D 全管线集成 + Cutie 2D 跟踪 + Kalman 15D 双源融合

### FoundationPose Coordinator 节点

- **新增 `foundation_pose_coordinator.py`**: 替代 tracking_pkg + object_pose_pkg 的 v3 管线协调器
  - 首帧管线: VLM bbox → SAM-HQ 分割 → Hunyuan3D mesh 生成 → FP register → Cutie init → Kalman 融合
  - 跟踪循环: Cutie 30Hz 2D mask + FP 5Hz 异步 6D
  - 多物体支持: 每个物体独立 `ObjectSession`，共享 Cutie 单例模型
  - `/foundation_pose/init` 服务供 VLM 触发

### 客户端模块

- **`fp_client.py`**: FP ZMQ REQ/REP 客户端 (ping/register/track_one/track_seq/reset)
- **`samhq_client.py`**: SAM-HQ HTTP /segment 客户端，bbox prompt 分割
- **`hunyuan3d_client.py`**: Hunyuan3D 异步网格生成 + 轮询进度，180s 超时
- **`glb_utils.py`**: GLB mesh 缓存 (MD5 去重)、GLB→OBJ 转换 (trimesh)、尺寸估算、缩放
- **`cutie_engine.py`**: Cutie VOS 模型封装，单例共享，BGR→RGB，可配置内部分辨率

### Kalman 15D 升级

- **`kalman6D.py`**: 状态从 12D 升级到 15D，新增 `ox, oy, oz` offset 学习
  - 双测量源: `update_6d()` (FP 位姿) + `update_xyz()` (Cutie 位置)
  - 新增噪声参数: `r_cutie_xy`, `r_cutie_z`, `q_offset`
  - numba JIT 加速，滤波在 camera_frame 系执行
- **`kalman_predictor_node.py`**: 双源订阅 + 双源融合逻辑
  - 订阅 `/object_pose/target` (FP 6D) + `/object_pose/cutie_pos` (Cutie 3D)
  - 移除 feedforward prediction (`get_future_pose`, `predict_mode`, `manual_predict_time`)

### GlobalPlanner 6D

- **`axis_align.py`**: 新增动态抓取轴计算
  - 从物体 6D 朝向多候选匹配 approach axis
  - 抓取可行性检查 (mesh 截面 vs gripper_width)
  - 构建 6D grip pose (rotation matrix → quaternion)
- **`global_planner_node.py`**: `use_dynamic_orientation` 参数控制 6D 抓取

### 其他

- **gravity_snap**: 自动修正无纹理物体 scorer 倾角 (默认开启, 阈值 30°)
- **debug_fp_bbox**: FP 3D bbox 投影到图像的点调试话题
- **`foundation_pose_bridge.py`**: 标记为 deprecated 的 PUSH/SUB bridge
- 新版 `meshes/` 分布式 mesh 缓存 (按物体名 + 内容哈希)
- **`magpie_inference.py`**: 新增 `/foundation_pose/init` 服务调用 (VLM 检测后自动触发 6D 管线)

### 退役 (v2 回退仍可用)

- `local_tracking_node` (OSTrack)、`object_pose_node` (深度投影) 在 v3 中不再运行
- `action_executor_pkg`、`voice_command_pkg` 已从源码树中移除

### 受影响文件

- 新增: `foundation_pose_coordinator.py`, `cutie_engine.py`, `fp_client.py`, `samhq_client.py`, `hunyuan3d_client.py`, `glb_utils.py`
- 重写: `kalman6D.py`, `kalman_predictor_node.py`, `kalman_predictor.yaml`
- 修改: `magpie_inference.py`, `global_planner_node.py`, `axis_align.py`, `global_planner.yaml`, `magpie_interfaces/msg/ObjectPose.msg`
- 废弃: `foundation_pose_bridge.py` (deprecated), `remote_foundation_pose_client.py`
- 移除: `action_executor_pkg/`, `voice_command_pkg/`
- 文档: 新增 `docs/architecture/foundationpose_pipeline.md`

---

## 2026-06-26 — CycloneDDS 禁用 + Global Planner 抓取优化 + UR 控制参数调整

### CycloneDDS 临时禁用

- **原因**：CycloneDDS 绑定 lo 接口导致 UR 机械臂网络通信断开
- **影响**：`deploy.sh` 移除 CycloneDDS 环境变量导出和 `~/.bashrc` 写入；`RMW_IMPLEMENTATION` 不再强制设置
- 恢复默认 Fast-DDS 中间件以保证系统稳定性

### Global Planner：抓取阶段重构

- **grip_target 添加 workspace 约束**：在计算 `d_para` 之前对 `_grip_target` 调用 `clamp_to_workspace`，确保下探目标始终在工作空间内
- **抓取阶段流程重组**：`arm_cmd` 持续发布移到 phase 条件检查之后，避免冗余指令下发
- **沿轴最优抓取深度**：`_grip_target.z = obj.z - axis[2] * grip_tol[0]`，沿对齐轴反方向（物体上方）指向最优抓取深度，与 d_para 触发点一致
- **下探目标方向修复（严重 bug）**：原公式 `+ axis[2]` 将目标放在物体**下方** 0.23m，触发点在**上方** 0.23m，差 0.46m 导致 EE 过冲、夹爪提前闭合。已改为 `- axis[2]`（物体上方）
- **抬升方向修复**：`_actual_descent` 回退改为沿 `-axis`（下探反方向），`lift_z_margin` 仍沿 `_lift_direction`，避免水平偏移时的 XY 漂移和 Z 分量不足
- **参数调优**：`ee_obj_grip_dist_tol` [0.19, 0.25] → [0.23, 0.29]，适应实际抓取场景

### UR RTDE 控制优化

- **Ruckig 初始化优化**：移除 `servoStart` 前的多余 `stop_servo()` 调用，避免不必要伺服停止
- **关节控制参数降低**：`joint_ruckig_max_acceleration` [25.0]×6 → [4.0]×6，`joint_ruckig_max_jerk` [300.0]×6 → [50.0]×6，减少关节空间运动的冲击
- **servoStop 制动强化**：减速度倍数 1.0x → 5.0x，确保急停响应更快
- **调试开关整理**：
  - `debug_replan`、`debug_timing` 默认 `false`
  - 新增 `debug_stop` 参数控制 stop 命令日志输出
  - `debug_depth` 默认 `false`（关闭 object_pose 深度调试日志）

### OSTrack GPU 支持优化

- 设备检测逻辑改进：`device == 'cuda'` → `'cuda' in str(device)`，支持更广泛 CUDA 设备名
- FP16 推理前增加 `torch.cuda.is_available()` 检查
- 修复模型初始化时 `device` 参数传递

### 受影响文件

- 修改：`deploy.sh`、`src/global_planner_pkg/config/global_planner.yaml`、`src/global_planner_pkg/global_planner_pkg/global_planner_node.py`、`src/ur_rtde_control_pkg/config/ur_rtde_controller.yaml`、`src/ur_rtde_control_pkg/ur_rtde_control_pkg/ur_rtde_controller_node.py`、`src/ur_rtde_control_pkg/ur_rtde_control_pkg/rtde_session.py`、`src/tracking_pkg/tracking_pkg/core/ostrack_tracker.py`、`src/object_pose_pkg/config/object_pose.yaml`、`docs/trouble/laggingbug.md`

---

## 2026-06-25 — Global Planner 限位感知 + CycloneDDS 低延迟 + 相机优化

### Global Planner：下探与抬升增强

- **下探 stale 等待参数化**：硬编码 2s → 新增 `grip_stall_timeout` 参数（默认 3.0s）
- **workspace 限位感知**：新增 `is_segment_blocked()` 检测 EE→目标射线是否被凸包截断。被堵住时 `hit_max` 立即触发夹紧，不等待 stale
- **抬升天花板检测**：抓取/释放抬升目标若超出 workspace 顶面，EE 到顶稳定后即判定到位，不再死等永远无法到达的抬升目标
- **参数调优**：`track_safe_dist_obj` 0.28→0.32，`move_to_stable_timeout` 3.0→1.0，`lift_z_margin` 0.0→0.1

详见 `docs/dev_log/2026-06-25.md`

### CycloneDDS 低延迟 DDS 中间件

- 切换默认 RMW 实现：Fast-DDS → **CycloneDDS**（`rmw_cyclonedds_cpp`）
- 新增 `cyclonedds_lowlatency.xml` 最小配置（`<Domain id="any"/>`）
- 环境变量写入 `~/.bashrc` 永久生效
- `requirements_ros.txt` 新增 `ros-humble-rmw-cyclonedds-cpp` 依赖

### 相机出图延迟优化

- **根因**：`position_smoothing_alpha=0.05` 时间常数 ~640ms，导致 3D 位姿严重滞后
- **修复**：`position_smoothing_alpha` 调整为 **1.0**（禁用平滑，获取实时位姿数据）
- **队列瘦身**：图像订阅队列 5→1、深度图 QoS depth 5→1（旧帧立即丢弃）
- **冗余关闭**：Kinect body_tracking、IMU 发布关闭
- 新增 `docs/trouble/camera_latency_debug.md`：完整延迟排查与优化文档

### 部署脚本

- 新增 `deploy.sh` 一键启动脚本：自动激活 conda、source 工作空间、修复 openssl 冲突、启动管线
- 支持 `tracking_test` / `full` 两种模式
- 移除过时的 `setup_ur5.bash` 和 `source_workspace.sh`（功能已迁移）

### 环境文档更新

- conda 环境名称统一：`kielas` → `magpie`
- 更新环境配置脚本中的路径和环境名称引用
- 优化依赖安装流程，分离 apt 和 pip 依赖管理
- 新增 `.env` 到 `.gitignore`

### 受影响文件

- 新增：`deploy.sh`、`cyclonedds_lowlatency.xml`、`docs/trouble/camera_latency_debug.md`、`docs/dev_log/2026-06-25.md`
- 修改：`src/global_planner_pkg/config/global_planner.yaml`、`src/global_planner_pkg/global_planner_pkg/constraint.py`、`src/global_planner_pkg/global_planner_pkg/global_planner_node.py`、`requirements_ros.txt`、`src/object_pose_pkg/config/object_pose.yaml`、`.gitignore`、`README.md`、`docs/setup/environment.md`、`requirements.txt`
- 删除：`setup_ur5.bash`、`source_workspace.sh`

---

## 2026-06-24 — Global Planner 核心重构 + object_pose/kalman 停止后消息残留修复

### 📌 关键 Bug 修复：stop 后消息残留

- **object_pose_node**: `_stop_callback` 仅清空缓存但未阻止 `_on_sync_data` 重新填充 → 新增 `_stopped` 标志，stop 后 3 秒内拒绝处理所有在途/残留消息，超时自动恢复
- **kalman_predictor_node**: 同机制，`_on_target` 入口检查防止 stop 后重新创建 tracker
- 根因：异步 `/tracking/stop` + `ApproximateTimeSynchronizer` buffer + ROS2 队列残留消息在 stop 后仍流入回调
- 连锁影响：object_pose 继续发 `/object_pose/target` → kalman 重建 tracker → marker 继续显示 → "消息残留且不更新"

### 架构变革

- **从世界 Z 轴切到对齐轴（Alignment Axis）**：MOVING 跟踪位置、GRIPPING 下探方向、RELEASING 抬升方向全部以对齐轴（当前 Z-down）为基准
- **约束圆 → 沿轴分解**：垂轴分量 = 法平面逼近判定，沿轴分量 = 下探深度判定
- **唯一限位**：`clamp_to_workspace`（ConvexHull 射线求交）是所有位置指令的最终仲裁者，中间所有 Z 限位参数删除

### 参数清理

- 新增 3 参数：`track_safe_dist_obj`、`ee_is_close_dist_tol`、`ee_obj_grip_dist_tol`
- 删除 14 参数：`track_z_offset`、`grasp_circle_radius`、`track_circle_radius`、`grip_z_offset`、`grip_z_clamp`、`move_to_z_min_clamp`、`z_release_start_dist`、`z_release_end_dist`、`z_safety_height`、`pose_wait_poll_sec`、`move_to_tracking_timeout_sec`、`gripper_cmd_delay_sec`、`servol_lookahead_time`、`servol_gain`

### Bug 修复

- GRIPPING 3D 球距离 → 沿轴 1D 距离（修复高物体高空截胡 + 矮物体永不触发）
- GRIPPING 误触发：`hit_max + stalled(2s 无新低 d_para)` 替代 `hit_max + _check_ee_stable(0.5s)`
- `_build_track_pose` 目标 Z 方向写反（`+axis` → `-axis`）

### Constraint 精简

- 移除 `z_clamp`、`check_grasp_trigger`、`check_track_trigger`（3 死方法）
- 构造函数 7 参 → 1 参

---

## 2026-06-24 (续) — 多对象位姿批处理 + approach 偏移修复 + 调试开关整理

### 📌 Object Pose 多对象位姿估计重构

- **移除 `message_filters.ApproximateTimeSynchronizer`**：原设计 1对1同步在 ≥3 个对象时匹配不全，导致部分对象位姿丢失
- **改为批处理模式**：`/tracking/result` 缓存全量对象 → 深度帧到达时统一计算所有已缓存对象的 3D 位姿
- 新增 `tracking_cache_timeout` 参数（默认 2.0s），过期未更新的跟踪结果自动从缓存移除
- 新增 `_prune_tracking_cache()` 方法清理过期条目

### 📌 关键 Bug 修复

- **approach 偏移导致 stable 检测失败**：`perp_dist` 计算参考点从物体中心改为 `_build_track_pose` 目标位置，解决了 `approach_x_offset`/`approach_y_offset` 导致的 EE 永远无法满足垂轴距离判定的问题
- **接近冻结距离比较逻辑错误**：冻结判定时比较的是 `last_pos`(自身冻结位置) 与其他物体位置 → 改为比较 `pos_now`(当前实测位置) 与其他物体缓存位置，修复两个物体同时冻结后永远无法解冻的 bug

### 调试开关整理

| 节点 | 新增/改动 | 说明 |
|------|-----------|------|
| `object_pose` | `debug_depth`（默认 false） | 控制深度调试日志输出 |
| `object_pose` | `debug_freeze`（默认 false） | 控制冻结状态日志输出 |
| `ur_rtde_control` | `debug_servo`（默认 false） | 控制 servoJ 关节指令日志输出 |
| `global_planner` | `debug_tracking` → false | 关闭生产环境跟踪调试 |
| `global_planner` | `debug_timing` → false | 关闭生产环境时延统计 |

### 参数调整

| 参数 | 改前 | 改后 |
|------|------|------|
| `ee_obj_grip_dist_tol` | [0.14, 0.23] | [0.19, 0.25] |
| `approach_x_offset` | -0.0 | -0.05 |
| `approach_y_offset` | 0.0 | 0.05 |
| `depth_percentile` | 10.0 | 25.0 |
| `proximity_freeze_distance` | 0.15 | 0.05 |
| `workspace_corners` | 旧24元素 | 新24元素（重新标定） |
| 标定文件 | 2026-06-09 版 | 2026-06-24_04-17-01 版 |

### kalman_predictor 停止保护增强

- `_stop_callback` 新增 `_stopped` 标志 + 3 秒超时自动恢复（与 object_pose 同机制，防止 stop 后新消息重新创建 tracker）

### 受影响文件

- `src/object_pose_pkg/object_pose_pkg/object_pose_node.py` — 多对象批处理重构 + 冻结修复
- `src/object_pose_pkg/config/object_pose.yaml` — 新增 `debug_depth`/`debug_freeze`/`tracking_cache_timeout`
- `src/global_planner_pkg/global_planner_pkg/global_planner_node.py` — perp_dist 参考点修正
- `src/global_planner_pkg/config/global_planner.yaml` — 参数调优 + 关闭 debug
- `src/kalman_predictor/kalman_predictor/kalman_predictor_node.py` — 停止保护
- `src/ur_rtde_control_pkg/config/ur_rtde_controller.yaml` — 新增 `debug_servo`
- `src/ur_rtde_control_pkg/ur_rtde_control_pkg/ur_rtde_controller_node.py` — `debug_servo` 条件判断
- `src/object_pose_pkg/json/2026-06-24_04-17-01_calibration*.json` — 新版标定文件
- `src/magpie_bringup/launch/full_pipeline_ur5.launch.py` — 更新标定文件引用

---

## 2026-06-22 — servoJ 关节空间控制 + IK 求解器 + Batch OSTrack

### 新增 joint-space 控制通道

- **双控制模式**：`control_mode` 参数切换 `cartesian`（servoL，默认）/ `joint`（servoJ）
- **`rtde_session.py`**：RTDE 线程安全会话封装（重连、IK 分发、servo 周期管理）
- **`ur5_ik_solver.py`**：Python Newton-Raphson 数值 IK（本地 / ur_rtde / trac_ik 三引擎）
- **`JointRuckigInterpolator`**：关节空间 Ruckig OTG（[q1..q6] 弧度域，±π unwrap）

### Cartesian → Joint 完整链路

```
arm_cmd → IK solve → JointRuckig.set_target()
  → JointRuckig.step() → servoJ(q, ...) → UR5
```

IK 去重（0.5mm 死区）+ 跳变抑制（`ik_jump_reject_rad`）+ 连续失败保护（10 次→停）。

### Global Planner 增强

- 稳定检测：累积位移检查（3cm 阈值），防止 Kalman 平滑导致误触发
- `debug_timing`：日志打印管道延迟（感知→规划，ms）
- 位姿通知队列 `pop_notify()`

### Object Pose 零分配重构

- 预分配缓冲区消除每帧 small-array alloc
- 按需形态学闭运算（有效像素 ≥ 70% 跳过）
- 发布限流 15ms 间隔

### OSTrack Batch + torch.compile

- `track_batch()`：一次 forward 推理所有 session（B=3 ~62ms on GTX 1660）
- GPU 能力检测（GTX 1660 无 Tensor Cores → 禁用 FP16）
- `torch.compile` 预热（CE mask 必须为 bool tensor）
- 时序统计每 100 帧输出

### 参数变更

| 参数 | 改前 | 改后 |
|------|------|------|
| `manual_predict_time` | 0.5 s | 0.15 s（匹配实测~80ms 延迟） |
| `arm_cmd_rate` | 50 Hz | 100 Hz |
| `use_fp16` | (none) | `false` |
| `use_compile` | (none) | `false` |

### 受影响文件

详见 `docs/dev_log/2026-06-22.md`

---

## 2026-06-07 — 参考实现 RobotController

### 新增

- `others/RobotController/InstructionExecutor.py`（1485 行）：纯 Python 指令执行器参考实现
- `others/RobotController/realTimeRuckig.py`（560 行）：Cartesian Ruckig 实时插值
- `others/RobotController/realTimeRuckig_Quaternion.py`（541 行）：四元数 Ruckig 变体
- 决策层与控制层架构中文文档
- 更新包审计报告 `package_audit_all.md`

详见 `docs/archive/2026-06-07.md`

---

## 2026-06-11 — global_planner 安全约束与抓取修复

### 阶段一：工作空间安全

- **3D 凸包约束**：基于 `scipy.spatial.ConvexHull` 面方程系统，替代简易 AABB
- **射线求交钳制**：越界目标点通过射线与凸包表面精确求交，强制钳制在边界内
- **跟踪对齐判定圆**：新增 `track_circle_radius`（0.06m），与 `grasp_circle_radius`（0.13m）分离实现双圆级联触发

### 阶段二：动态姿态与跟踪控制

- **动态姿态对齐开关**：`use_dynamic_orientation` 参数控制是否基于 6D 预测计算朝向
- **跟踪停止功能**：状态机退出 MOVING 时停止 servoL，防止指令残留
- **简化抓取轨迹**：移除冗余阶段细分，线性下探替代多阶段计算
- **VLM 任务抢占**：新 JSON 随时中断当前 acts 队列

### 阶段三：卡尔曼停止服务

- 新增 `/kalman_predictor/stop` 服务，状态转换时冻结滤波输出
- `global_planner` 集成 `KalmanStopClient`，MOVING→IDLE/GRIPPING 时调用

### 受影响文件

详见 `docs/archive/2026-06-11.md`

---

## 2026-06-10 — OSTrack + 3D 质心算法

### 跟踪算法替换：CSRT → OSTrack-256

- 基于 ONNX Runtime 推理，256×256 输入
- 光照、遮挡、旋转场景下显著提升跟踪鲁棒性

### 3D 质心优化

- 底部 ROI 加权质心替代 bbox 中心单点深度
- 深度直方图统计剔除离群值
- 近距离冻结功能（`freeze_distance_threshold`）

### 受影响文件

- 新增：`ostrack_tracker.py`、`ostrack_migration.md`、`csrt_tracking_issues.md`
- 修改：`object_pose_algorithm.py`、`object_pose_node.py`、`object_pose.yaml`

详见 `docs/archive/2026-06-10.md`

---

## 2026-06-09 — 工作空间可视化 + 跟踪测试

### 新增

- `workspace_visualizer.py`：RViz 中绘制青色凸包线框
- `tracking_test_node.py`：独立跟踪测试调试节点
- `tracking_test_ur5.launch.py`：跟踪测试专用启动文件

### 修改

- `pose_manager.py`：`use_dynamic_orientation` 开关 + 完整 Pose 返回
- Kalman 预测器参数微调

详见 `docs/archive/2026-06-09.md`

---

## 2026-06-08 — 决策层重构 & 包重命名: global_executer → global_planner

### 变更

- `src/global_executer_pkg/` → `src/global_planner_pkg/`
- `GlobalExecutorNode` → `GlobalPlannerNode`
- 节点名 `global_executer_node` → `global_planner_node`
- 所有相关文件（launch、config、setup.py、package.xml）同步更新
- 更新所有文档引用和工具脚本

详见 `docs/archive/2026-06-08.md`

---

## 2026-06-08 — 决策层重构设计定稿

### 背景

当前 Action 嵌套架构（`/action_executor/execute` → `/execute_pose`）同步阻塞导致实时性差，详见 `docs/architecture/trouble/tracking_defect_analysis.md`。

### 设计内容

- 新建 `global_planner_pkg` 替代 `action_executor_pkg`，完全放弃 ROS Action
- VLM fire-and-forget（Topic），executor 抢占总线
- moveTo 统领下探/抬升：Z 轴动态约束 + 约束圆触发抓取 + 轴对齐算法
- ur_rtde_control 加 Topic 订阅，支持 servoL（跟踪）+ moveL（gohome）
- vlm_engine ActionClient → Topic
- gripper_pkg init 自动 release

详见 `docs/architecture/design/decision_layer_refactor.md`

### 受影响文件

- 新增：`docs/architecture/design/decision_layer_refactor.md`
- 更新：`docs/architecture/trouble/tracking_defect_analysis.md`（新增"架构根源：层级 Action 嵌套"一节）

---

## 2026-06-04 — object_pose 深度采样算法修复

### 问题

斜视俯拍场景下，原始算法 bbox 中心 + 30th 分位深度的组合导致机械臂抓取位置系统性偏向物体后方。

### 修复

- 深度 ROI 从 bbox 中心区域 → **bbox 底部 1/3 区域**（瞄准物体与桌面接触面）
- 深度取值从 30th 分位 → **可配置分位数**（默认 10th，参数 `depth_percentile`）
- 反投影点从 bbox 中心 → **底部 ROI 中心**
- `get_depth_in_bbox()` 返回值从 `float` 扩展为 `(depth, u_proj, v_proj)`

### 受影响文件

`object_pose_algorithm.py`, `object_pose_node.py`, `object_pose.yaml`, 6 份架构/包文档

### 参数

新增 `depth_percentile`（默认 10.0）：越小越靠物体前表面，越大越抗噪偏后

详见 `docs/archive/2026-06-04.md`

---

## 2026-05-26 — Kalman 预测器集成
> 分支：`feature/q5-dual-arm`

---

## 变更概述

为传送带分拣场景接入 **`kalman_predictor`** 节点。`action_executor_pkg` 全面切换为使用 `/object_pose/predicted`（卡尔曼滤波 + 前馈预测位姿），补偿视觉→控制链路的系统延迟，解决 moveTo 追不上移动物体的问题。

### 核心决策：全通道使用 predicted，移除内部跳变过滤

原先的"双通道"方案（predicted 做目标、raw 做判断）经审查发现存在根本矛盾——目标坐标系与判断坐标系不一致会导致系统性 3cm 偏差。最终采用**单通道 + 参数回退**：

- 所有环节（目标构建、远近场判断、grip 锁定）统一使用 `/object_pose/predicted`
- 跳变过滤交给 `kalman_predictor` 内部 `max_jump_dist` 处理，`execute_move_to` 中直接移除
- 通过 `pose_topic` 和 `use_predicted_pose` 参数支持一键回退到旧行为

---

## 新增文件

| 文件 | 说明 |
|------|------|
| `kalman_prediction_integration_plan.md` | 接入方案设计与评估（问题诊断、方案推演、实现步骤、测试指标） |
| `action_executor_pkg_详解.md` | `action_executor_pkg` 逐文件代码详解 + ROS2 Action 机制入门 |
| `src/kalman_predictor/` | Kalman 预测器完整包（含 6 维 CV 滤波器 + 状态机 + 前馈预测节点） |

---

## 修改文件

### `src/action_executor_pkg/action_executor_pkg/object_pose_manager.py`

- 构造器新增 `topic_name` 参数（默认 `/object_pose/target`），订阅话题改为动态传入
- 其余接口不变，向后兼容

### `src/action_executor_pkg/action_executor_pkg/action_executor_node.py`

- 新增参数 `pose_topic`（默认 `/object_pose/predicted`）
- 新增参数 `pose_topic_fallback`（默认 `/object_pose/target`）
- 新增参数 `use_predicted_pose`（默认 `True`，设为 `False` 恢复旧行为）
- `ObjectPoseManager` 创建时传入 `pose_topic` 参数
- 启动日志新增当前订阅的话题名称

### `src/action_executor_pkg/action_executor_pkg/executors/atomic_actions.py`

- `execute_move_to`：删除内部跳变过滤逻辑（`jump > move_to_pose_jump_reject` 判断块），`last_valid_pose` 直接覆盖为最新位姿
- `execute_move_to_new`：同上
- `_get_object_pose_in_base`、`execute_grip`、`execute_release`、`_build_move_to_hover_pose`：无需改动

---

## 数据流变化

```
改前：
  /object_pose/target → ObjectPoseManager → execute_move_to
    └── 无延迟补偿，arm 永远追历史位置

改后：
  /object_pose/target → kalman_predictor → /object_pose/predicted
                                              │
                                              └── ObjectPoseManager → execute_move_to
                                                    └── predicted_pos = raw_pos + velocity × (manual_time + system_delay)
```

---

## 回退方式

```bash
# 关闭卡尔曼预测，回到旧行为
ros2 run action_executor_pkg action_executor_node \
  --ros-args -p pose_topic:=/object_pose/target -p use_predicted_pose:=False

# 或者直接停用 kalman_predictor 节点
```

---

## 启动链路

```bash
# 感知
ros2 run object_pose_pkg object_pose_node

# 卡尔曼预测（插入层）
ros2 launch kalman_predictor kalman_predictor.launch.py

# 动作执行（默认使用 predicted）
ros2 run action_executor_pkg action_executor_node
```

---

## 上机验证清单

| 验证项 | 方法 |
|--------|------|
| predicted 领先 target | `ros2 topic echo /object_pose/target` vs `/object_pose/predicted` |
| static 物体行为不变 | 速度应收敛为 0，predicted ≈ raw |
| moveTo 能否追上 | 观察远场跟踪日志，确认无频繁重规划 |
| 近场锁定→hover 到位耗时 | 日志计算，决定 `manual_predict_time` 是否需要调大 |
| grip 偏差 | 对比锁定 predicted 位姿 vs 实际下探位姿 |
