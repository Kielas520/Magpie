# 开发变更日志

> 日期：2026-05-28
> 分支：`feature/q5-dual-arm`

---

## 变更概述

修复 `orbbec_camera` 编译失败问题——OrbbecSDK 捆绑库缺少 `libOrbbecSDK.so` 符号链接，导致链接器无法找到 `-lOrbbecSDK`，进而阻塞全工作空间编译。

### 根因

`orbbec_camera/SDK/lib/x64/` 目录下只有 `libOrbbecSDK.so.2`（soname）和 `libOrbbecSDK.so.2.7.2`（实际库），缺少链接器所需的 `libOrbbecSDK.so`。

### 修复

```bash
ln -sf libOrbbecSDK.so.2 libOrbbecSDK.so
```

### 影响

`orbbec_camera` 编译通过，其余 12 个被中止的包可正常编译。

---

> 日期：2026-05-26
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
