# 传送带包裹分拣——追踪预测增强方案

> 作者：[待填]  
> 日期：2026-05-23  
> 版本：v1.0  
> 状态：待评审

---

## 一、背景与问题

### 1.1 当前系统

Magpie项目已在 Piper 机械臂上实现端到端闭环：

```
相机 → VLM推理 → CSRT追踪 → 3D位姿估计 → 动作执行 → 机械臂控制
```

### 1.2 场景

物流流水线传送带分拣包裹。末端为多触点吸盘，抓取平放在传送带上的箱子。

### 1.3 核心问题：跟踪跟不上

当前 `tracking_pkg`（OpenCV CSRT）是**纯反应式追踪**——它只能告诉你物体"上一帧在哪"，不能告诉你"下一帧会在哪"。传送带上箱子在运动中，整个系统存在固有延迟：

| 延迟环节 | 典型耗时 |
|----------|----------|
| 相机曝光 + 图像传输 | ~30 ms |
| CSRT 追踪计算 | ~5-10 ms |
| ROS 消息传输 | ~1-5 ms |
| 3D 位姿计算（深度投影 + TF） | ~5-10 ms |
| 动作决策 | ~2-5 ms |
| 机械臂运动延迟 | ~50-200 ms |
| **总计** | **~100-250 ms** |

以传送带速度 0.3 m/s 计算，250ms 延迟意味着箱子已经移动了 **7.5 cm**。吸盘可能落在箱子后方或边缘，导致抓取失败。

### 1.4 为什么不改 CSRT

CSRT 在Magpie架构中承担了两个职责，但这两个职责是**冲突的**：

1. **保持器（holder）**：锁定 VLM 识别到的物体，为后续位姿估计提供持续输入
2. **追踪器（tracker）**：真正跟踪物体在图像中的运动

当 VLM 重新检测场景时，`/tracking/start` 会销毁旧追踪器并创建新的——这意味着 CSRT 的"追踪"状态被周期性地重置。更换追踪算法不能解决这个架构冲突。

**正确做法**：在 CSRT 下游（3D 位姿层）加预测，让预测器独立于 VLM 重检测周期。

---

## 二、方案概述

### 2.1 核心思路

在 `object_pose_pkg` 和 `action_executor_pkg` 之间插入一个 **Kalman 预测节点**。它订阅原始的 3D 物体位姿，对每个物体维护一个卡尔曼滤波器，输出**预测到系统延迟之后的位置**。

### 2.2 为什么在 3D 层做预测而不是 2D 层

| | 2D 图像空间预测 | 3D 基座空间预测（本方案） |
|------|-----------------|-------------------------|
| 运动模型 | 非线性（透视、尺度变化） | 线性匀速运动（传送带特性） |
| VLM 重检测影响 | bbox 跳变 → 滤波器爆炸 | 位姿不变，物体不跳 |
| 测量丢失 | session_id 变更 → 无法关联 | object_name 不变 → 自然关联 |
| 传送带物理约束 | 无法利用 | 可直接建模（等速、固定 Z） |

### 2.3 插入位置（不改动现有代码）

```
/tracking/result → object_pose_pkg → /object_pose/target
                                          │
                                     【新增】kalman_predictor
                                          │
                                          ▼
                              /object_pose/predicted
                                          │
                                          ▼
                               action_executor → moveTo
```

`action_executor_pkg` 只需**把订阅话题名从 `/object_pose/target` 改为 `/object_pose/predicted`**，其余零改动。

---

## 三、详细设计

### 3.1 节点：`kalman_predictor`

**启动命令**
```bash
ros2 run kalman_predictor kalman_predictor_node \
  --ros-args -p prediction_horizon_sec:=0.2 -p lost_timeout_sec:=0.5
```

### 3.2 单物体卡尔曼滤波器定义

**状态向量（6 维）**

```
x = [pos_x, pos_y, pos_z, vel_x, vel_y, vel_z]
```

**测量向量（3 维，来自 ObjectPose）**

```
z = [pos_x, pos_y, pos_z]
```

**状态转移（恒定速度模型）**

```
     ┌ 1  0  0  dt  0   0 ┐
     │ 0  1  0  0   dt  0 │
F =  │ 0  0  1  0   0   dt│
     │ 0  0  0  1   0   0 │
     │ 0  0  0  0   1   0 │
     └ 0  0  0  0   0   1 ┘
```

**测量矩阵**

```
     ┌ 1  0  0  0  0  0 ┐
H =  │ 0  1  0  0  0  0 │
     └ 0  0  1  0  0  0 ┘
```

**过程噪声协方差 Q**

```
Q_pos = process_noise_pos² * dt   (位置噪声, 默认 1e-3)
Q_vel = process_noise_vel² * dt   (速度噪声, 默认 0.1)

Q = diag([Q_pos², Q_pos², Q_pos², Q_vel², Q_vel², 0])
```

**测量噪声协方差 R**

```
R = measurement_noise_xyz² * I₃    (默认 5e-3)
```

**初始协方差 P₀**

```
P₀ = diag([0.1,  0.1,  0.01, 1.0, 1.0, 0])
            ↑     ↑     ↑     ↑    ↑   ↑
           x     y     z    vx   vy  vz
```

- 位置初始方差较大 → "前几帧我不信自己的位置"
- 速度初始方差更大 → "前几帧我不信自己的速度"
- 速度收敛需要 3-5 帧测量

### 3.3 共享速度机制（核心创新）

#### 问题

传送带上所有箱子在同一条皮带上运动，具有相同的速度。单个物体短暂丢失测量时（遮挡、CSRT 瞬丢），其 Kalman 的速度估计会因缺少测量输入而漂移。

#### 方案：共享速度池

```
共享速度 = 所有物体 KF 速度估计的算术平均（平权）

规则:
  1. 物体有测量 → KF update → 更新池中该物体速度
  2. 物体丢失   → 速度冻结在池中 → 不更新但也不删除
  3. 新物体首帧 → KF 速度初始化为当前共享速度（低配重入池）
```

#### 低配重入池

新物体首帧没有自己的速度估计，需要借用共享速度。但新物体本身不应该污染共享速度——它还没收敛。

| 物体状态 | 度量帧数 | 是否入池 | 池中权重 |
|----------|----------|----------|----------|
| 新物体 | < min_converge_measurements (3) | 否 | 0 |
| 成熟物体 | >= 3 | 是 | 1 |
| 丢失物体 | 任何 | 是（冻结） | 1（历史值） |

#### Z 轴硬约束

传送带上箱子高度不变，因此：

```
shared_vz = 0          （恒为 0，不参与平均）
P₀ 中 vz 的协方差 = 0  （不估计 Z 方向速度）
Q 中 vz 的噪声 = 0     （过程模型不给 Z 速度加噪声）
```

### 3.4 物体生命周期管理

```
                    /object_pose/target 中出现新 object_name
                                 │
                                 ▼
                        ┌──────────────┐
                        │   CREATED    │
                        │  创建 KF     │
                        │  速度=shared │
                        │  frames < 3  │ ← 低配重期，不入池
                        └──────┬───────┘
                               │ 收到 >= 3 帧测量
                               ▼
                        ┌──────────────┐
                        │    ACTIVE    │
                        │  正常 update │
                        │  入速度池    │
                        └──────┬───────┘
                               │ 连续 misses
                               ▼
                        ┌──────────────┐
                        │    MISSED    │
                        │  只 predict  │
                        │  速度冻结在池│
                        └──────┬───────┘
                               │ misses > lost_timeout_sec
                               ▼
                        ┌──────────────┐
                        │   REMOVED    │
                        │  删除 KF     │
                        │  2s 后移出池  │ ← 给后续新物体留参考缓冲
                        └──────────────┘
```

### 3.5 预测 horizon 叠加

Kalman 滤波给出的是**当前时刻最优估计**。预测在输出层线性叠加：

```
predicted_x = kf_filtered.x + shared_vx * prediction_horizon_sec
predicted_y = kf_filtered.y + shared_vy * prediction_horizon_sec
predicted_z = kf_filtered.z + 0
```

`prediction_horizon_sec` = 实测的系统总延迟（需要标定）。

### 3.6 共享速度软修正

每个定时器周期，对每个 KF 施加一次轻微的速度修正：

```
修正量 = (shared_velocity - kf_velocity) * soft_gain
```

`soft_gain` 建议 0.05。作用是让独立 KF 的速度缓慢趋向共享值。太小约束弱，太大丧失独立性。**最终值需在 rosbag 回放中实测。**

### 3.7 ROS 接口

| 方向 | 话题 | 类型 | 帧 ID |
|------|------|------|-------|
| 订阅 | `/object_pose/target` | `ObjectPoseArray` | `base_link` |
| 发布 | `/object_pose/predicted` | `ObjectPoseArray` | `base_link` |

**参数**

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `prediction_horizon_sec` | double | 0.2 | 系统延迟预测补偿（秒） |
| `lost_timeout_sec` | double | 0.5 | 物体丢失多久后剔除（秒） |
| `publish_rate` | double | 30.0 | 预测话题发布频率 (Hz) |
| `min_converge_measurements` | int | 3 | 物体入速度池的最少收敛帧数 |
| `shared_velocity_soft_gain` | double | 0.05 | 共享速度软修正系数 |
| `process_noise_pos` | double | 1e-3 | 位置过程噪声标准差 |
| `process_noise_vel` | double | 0.1 | 速度过程噪声标准差 |
| `measurement_noise_xyz` | double | 5e-3 | 测量噪声标准差 |
| `velocity_retain_after_removal_sec` | double | 2.0 | 物体删除后速度在池中保留时长 |

---

## 四、实施 Plan

### Phase 1：依赖确认（半天）

- [ ] 确认 `python3-numpy` 已安装（Kalman 矩阵运算）
- [ ] 确认 `magpie_interfaces` 中 `ObjectPoseArray` 可直接复用
- [ ] 确认 `action_executor_pkg` 中订阅话题是否已参数化（如未，需加参数）

### Phase 2：核心节点开发（1-2 天）

- [ ] 创建 `kalman_predictor` 包（`ament_python`）
  - `package.xml`、`setup.py`、`setup.cfg`
- [ ] 实现 KalmanFilter 类（单物体 6 维 CV 模型）
  - `predict(dt)` / `update(z)` / 状态读取
  - 手动写 KF（Kalman gain 计算），不依赖第三方库
- [ ] 实现 KalmanPredictorNode（主节点）
  - 订阅 `/object_pose/target` 回调
  - 物体生命周期管理（创建/更新/丢失/删除）
  - 共享速度池管理
  - 定时器回调：预测 + 软修正 + horizon 叠加 + 发布
- [ ] 参数声明与读取

### Phase 3：接入现有链路（半天）

- [ ] `action_executor_pkg` 中 `object_pose_manager.py`：订阅话题名参数化
- [ ] 测试启动顺序：原链路 + kalman_predictor + action_executor 指向 `/object_pose/predicted`

### Phase 4：标定与调参（1 天）

- [ ] 测量系统延迟（`prediction_horizon_sec`）
  - 方法：打时间戳，记录"收到新追踪帧 → 机械臂开始响应"的时间差
- [ ] 录制传送带运行 rosbag
- [ ] rosbag 回放调参：
  - 对比 `/object_pose/target`（原始）与 `/object_pose/predicted`（预测后）
  - 调 `measurement_noise_xyz` 使预测平滑
  - 调 `process_noise_vel` 使速度收敛速度合适
  - 调 `soft_gain` 使共享约束效果可感知但不拖慢独立响应
  - 调 `lost_timeout_sec` 确认丢帧容忍度

### Phase 5：真机验证（1 天）

- [ ] 低速传送带测试（`move_speed_rate:=20`）
- [ ] 逐步提升传送带速度和预测 horizon
- [ ] 统计抓取成功率（原始 vs 预测后）

---

## 五、预期效果

### 定量指标（目标值）

| 指标 | 当前（无预测） | 目标（有预测） |
|------|---------------|---------------|
| 抓取成功率 | [待测] | 提升 ≥ 20% |
| 位置误差（抓取点 vs 物体中心） | [待测] | 减小至 3cm 以内 |
| 丢帧容忍度 | 0 帧（一丢就乱） | 3-5 帧（~100-150ms） |

### 定性改善

- 物体短暂离开视野或追踪瞬丢时，预测器可以撑过丢失期
- 新物体从出现到收敛的时间缩短（共享速度提供初始先验）
- 传送带上多物体同时分拣时，速度估计可共用

---

## 六、风险与对策

| 风险 | 影响 | 对策 |
|------|------|------|
| 传送带速度不恒定（急停/变速） | 恒定速度模型失准 | 增大 `process_noise_vel`，加快滤波器自适应 |
| CSRT 漂移严重 | 预测器的输入本身就偏了 | 先评估 CSRT 稳定性（rosbag 分析），如果不控则考虑换追踪器 |
| 深度图噪声导致 Z 跳变 | Kalman 把 Z 跳变误认为真实运动 | Z 轴过程噪声 = 0 已处理 |
| 预测 horizon 参数未标定 | 预测过多或不足 | Phase 4 必须实测系统延迟 |
| 共享速度错误污染所有 KF | 一个坏估计传染全部 | 低配重入池机制 + soft_gain 可调 |

---

## 七、附录

### A. 与现有代码的接口零改动设计

`action_executor` 中需要改的只有一处——让订阅话题可配置：

```python
# object_pose_manager.py 修改前
self.pose_sub = self.create_subscription(
    ObjectPoseArray, '/object_pose/target', ...

# 修改后
self.declare_parameter('pose_topic', '/object_pose/target')
pose_topic = self.get_parameter('pose_topic').value
self.pose_sub = self.create_subscription(
    ObjectPoseArray, pose_topic, ...
```

启动时：
```bash
ros2 run action_executor_pkg action_executor_node \
  --ros-args -p pose_topic:=/object_pose/predicted
```

如果不传参数，行为完全不变（向后兼容）。

### B. 推荐的 rosbag 分析命令

```bash
# 录制
ros2 bag record /camera/color/image_raw /camera/depth/image_raw \
  /tracking/result /object_pose/target -o conveyor_test

# 离线回放 + 跑 kalman_predictor
ros2 bag play conveyor_test --clock
# 另一个终端
ros2 run kalman_predictor kalman_predictor_node

# 对比原始和预测
ros2 topic echo /object_pose/target   # 终端1
ros2 topic echo /object_pose/predicted  # 终端2

# 录下来做可视化对比
ros2 bag record /object_pose/target /object_pose/predicted -o comparison
```

### C. 后续扩展方向（非本次 scope）

- 传送带编码器信号接入（`u` 矩阵，精度更高）
- 基于预测轨迹的预抓取位姿（不等物体到位，提前下探）
- 多物体抓取顺序优化（基于预测轨迹的到达时间排序）
- 更换更强追踪器（如果 CSRT 漂移实在无法接受）
