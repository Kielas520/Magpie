# tracking_defect_analysis

> **状态：已解决。** 嵌套 Action 架构已被 v2 Topic 驱动架构取代，详见 `docs/design/new_planner_design.md`。

# 机械臂实时跟踪缺陷分析

> 问题现象：机械臂拿到目标姿态后 move 过去，物体位置已变更也不会灵敏更新运动目标，系统迟钝臃肿。
预期行为：物体到哪机械臂跟到哪，实时跟踪。
核心结论：**近远场判断逻辑”想”刷新 goal，但刷新 goal 的动作本身是同步阻塞的。通信机制掐死了逻辑。**
> 

---

## 数据流与频率错配

```
感知链路:  相机 30fps → CSRT 30Hz → 3D Pose 30Hz → Kalman 30Hz
控制链路:  ActionExecutor ~10Hz → ROS Action → UR5 moveL
机械本体:  UR5 RTDE 500Hz
```

三层频率：感知 30Hz，控制 ~10Hz（随时被阻塞拖到更低），机械 500Hz。**控制层频率只有感知层 1/3**，每 3 帧位姿数据才有一帧被读取，中间 2 帧直接睡过去。

---

## 架构根源：层级 Action 嵌套——用"事务"跑"实时"

系统依赖两层 Action 级联完成单一动作：

```
VlmRobotNode --Action--> /action_executor/execute (ExecuteTaskSequence)
                                |
                    +-----------+-----------+
                    |           |           |
                    v           v           v
                moveTo       grip       release
                    |           |           |
                    v           v           v
              ActionClient --Action--> /execute_pose (ExecutePose)
                                             |
                                             v
                                       UR5 RTDE moveL
```

**每一层 Action 都是完整的 request-feedback-result 三次握手**，Goal -> Accept -> Feedback 流 -> Result，涉及 ROS 序列化 -> DDS 发送 -> DDS 接收 -> Executor 回调调度。单次空载往返 >5ms。

**更致命的是同步阻塞嵌套**：

- `/action_executor/execute` 的 callback（`action_executor_node.py:207`）在处理 moveTo 时，通过 `call_execute_pose_action`（`atomic_actions.py:224`）**同步阻塞等待** `/execute_pose` 返回 result。moveTo 不完成，grip 不发。
- moveTo -> grip -> release 三个动作**严格串行**，每个动作内部又是一轮同步 Action 调用。
- 一次完整的"moveTo + grip + release"任务至少经历 3 次 Action 握手（加上 moveTo 内部可能多次 replan，实际可能 5-10 次）。

这相当于用数据库事务的模式跑实时伺服控制——每个子步骤都是"提交请求 -> 等待确认 -> 继续"。

### 对比：正确做法

| 阶段 | 当前（Action 嵌套） | 应有（直连 Topic/RTDE） |
|------|---------------------|------------------------|
| 通信模式 | 请求-响应（事务型） | 发布-订阅（流式） |
| moveTo 跟踪 | 每帧一次 Action goal（同步阻塞发） | 30-50Hz servoL 位姿流 |
| 动作衔接 | 等上一个 Action succeed 再发下一个 | motion blend，UR5 自动过渡 |
| 延迟来源 | Action 握手 + DDS 序列化 + isSteady x5 | 仅网络传输 (~1ms) |

### 延迟叠加估算（一次完整 moveTo）

```
Action 握手（goal accept）        : ~5-10ms
DDS 序列化/传输                   : ~2-5ms
RTDE moveL 执行 + isSteady x5    : 250ms+
Action result 回传                : ~5-10ms
action_executor 解析 result       : ~1ms
再发下一个 Action（grip）握手      : ~5-10ms
...
```

单次 moveTo 累积额外通信开销 **50-300ms**，远超 RTDE 直连的 <1ms。

**结论**：项目架构本末倒置——高层 Action（`/action_executor/execute`）为"事务发起者"，底层 Action（`/execute_pose`）为"执行者"。本应是 VLM 发一次指令 -> 控制循环高频流式下发轨迹点 -> 完成后回调通知，结果变成了 VLM 发指令 -> 阻塞等 moveTo 完成 -> 阻塞等 grip 完成 -> 阻塞等 release 完成。

---

## 问题一：所谓”非阻塞”发 goal 实际全程同步阻塞

`atomic_actions.py:180-206` `_send_execute_pose_goal_nonblocking`：

```python
def _send_execute_pose_goal_nonblocking(*, node, target_pose):
    # 阻塞点 ①：等 Action Server 上线（最长 5 秒）
    node.action_client.wait_for_server(timeout_sec=5.0)

    goal_msg = ExecutePose.Goal()
    goal_msg.target_pose.pose = target_pose.pose

    send_goal_future = node.action_client.send_goal_async(goal_msg)

    # 阻塞点 ②：等 Server 接受 goal（最长 5 秒）
    _wait_future_done(future=send_goal_future, timeout_sec=5.0)

    goal_handle = send_goal_future.result()
    goal_handle.get_result_async()   # ← 只有这行是"非阻塞"的
    return ...
```

“非阻塞”仅指发了 goal 之后**不等待机械臂运动完成**。发 goal 本身走了 `wait_for_server` + `send_goal_async` + 等 accept，全程同步阻塞。最好情况也要走完整 ROS 序列化 → DDS 发送 → DDS 接收 → 回调调度链路。

---

## 问题二：replan 路径的阻塞级联

`atomic_actions.py:399-406`，每次目标位移 >4cm 触发 replan：

```
delta > 4cm
  → _cancel_active_goal()          阻塞 ③：cancel_goal_async，等 cancel 被接受（最长 1s）
  → UR5 执行 stopL()               物理刹停（几百毫秒）
  → _send_execute_pose_goal_nonblocking()  阻塞 ① + ②（最长 10s）
  → 新 moveL() 开始执行
```

单次 replan 实际耗时 **300ms ~ 1s+**。在此期间 `execute_move_to` 的 while 循环卡在 `_cancel_active_goal()` 和 `_send_execute_pose_goal_nonblocking()` 内部，**不读位姿、不查 TF、不响应任何外部变化**。

这就形成了死循环：

```
物体移动 → 需要刷新 goal → 刷新 goal 要阻塞 → 阻塞期间物体继续移动
→ 刷新完发现物体又移了 → 又要刷新 → 又阻塞 → ...
```

越跟越慢，越慢越跟不上，跟不上了 timeout，最终表现为”定住不动”。

---

## 问题三：isSteady ×5 = 到达后至少空转 250ms

`ur_rtde_controller_node.py:270-279`：

```python
steady = ctrl.isSteady()
if steady:
    steady_count += 1
    if steady_count >= 5:   # 需要连续 5 次判定
        goal_handle.succeed()
```

监控循环 `time.sleep(0.05)`，需要连续 5 次 `isSteady()` 为 True。机械臂实际已到达，但 Action 状态仍是”执行中”，还要再等 5×50ms = **250ms 才返回 success**。

这 250ms 反噬跟踪循环：`result_future.done()` 终于为 True 时，物体早跑了。

---

## 问题四：跟踪循环是纯串行的——每步阻塞叠加

```python
while time.monotonic() < deadline:
    latest_pose = wait_for_pose(...)        # 阻塞 A：最长 3s
    # ... jump reject ...
    ee_pose = lookup_transform(...)          # 阻塞 B：最长 0.2s
    # ... 近场/远场判断 ...
    if far_field:
        if delta > 0.04:
            cancel_goal_async(...)           # 阻塞 C：最长 1s
            send_goal_nonblocking(...)       # 阻塞 D：最长 10s
    time.sleep(0.10)                         # 阻塞 E：固定 100ms
```

| 场景 | 单次迭代耗时 |
| --- | --- |
| 一切顺畅（缓存命中，无需 replan） | ~107ms |
| 位姿未到达（wait_for_pose 等满） | ~3000ms |
| 触发 replan（cancel + 重发顺利） | ~300ms |
| 触发 replan（server 忙，accept 超时） | ~5000ms |
| 触发 replan + cancel 超时 | **10s+** |

名义 10Hz，实际随时跌到 1Hz 以下。

---

## 问题五：重规划阈值 4cm

`atomic_actions.py:399`

```python
delta = _distance_xyz(desired_pose.pose.position, old_target.pose.position)
if delta > float(node.move_to_replan_pos_thresh):  # = 0.04m
```

物体缓慢漂移 3cm → 被忽略。物体连续移动每次 2-3cm → 每次循环 delta 都 <4cm → **永远不更新目标**。

---

## 问题六：位姿跳变拒绝太激进

`atomic_actions.py:325-330`

```python
if jump <= float(node.move_to_pose_jump_reject):  # = 0.08m
    last_valid_pose = latest_pose
else:
    # 跳变 >8cm → 直接丢弃！
```

循环 10Hz + 物体以 1m/s 移动 = 每次采样 10cm 位移 → **全部被当场丢弃**。

（`use_predicted_pose=true` 时 Kalman 输出跳过此逻辑，但 Kalman 源头数据也可能受影响。）

---

## 问题七：近场锁定过早

`atomic_actions.py:351-376`

```python
if xy_dist < float(node.move_to_lock_xy_thresh) or near_z:  # 8cm
    locked_pose = last_valid_pose  # 锁定
    # ... 发悬停位姿 ...
    return  # ← 退出，不再跟踪
```

离物体还有 8cm 就弃跟。`execute_move_to` 返回后 `execute_grip` 用锁定的旧位姿盲下探。

---

## 问题八：`execute_move_to_new` 是死代码

`atomic_actions.py:465` 注释”细节略有调整”，实际与 `execute_move_to` 100% 相同。`action_executor_node.py:344` 仍然调用旧版。

---

## 根本矛盾：定点 Action vs 连续伺服

ROS 2 Action 的设计模式是”发一个终点 → 执行到终点 → 返回结果”，适合离散任务。连续跟踪需要的是”每 20ms 读位姿 → 更新目标 → 平滑跟随”。当前代码试图用 cancel + 重发模拟伺服，但 cancel 要经 `stopL` 刹停，重发要走完整 goal 生命周期——越跟越慢。

|  | 当前做法 | 正确做法 |
| --- | --- | --- |
| 目标更新 | cancel 旧 goal → 等 stopL → 发新 goal | 直接 `moveL(新目标)` 或 `servoL(速度矢量)` |
| 控制频率 | ~10Hz，随时掉到 <1Hz | 50-100Hz |
| 接口 | ROS Action | 直接 RTDE |
| 运动模式 | 离散位姿 | 连续伺服 |
| 到达判断 | `isSteady ×5` (250ms) | 距离阈值 |

---

## 为什么旧 demo 能跟踪（推测）

1. 不经过 ROS Action，直接在控制循环里高频调 RTDE `moveL()` / `servoL()`
2. 无重规划阈值或阈值极小
3. 控制频率 >30Hz（`poll_sec` << 0.10）
4. 可能用 `servoL()` 而非 `moveL()`

---

## 修复建议（按优先级）

| # | 位置 | 当前值 | 建议值 | 说明 |
| --- | --- | --- | --- | --- |
| 1 | 控制链路 | ROS Action | 直连 RTDE `servoL` | **根本性修复**，消除所有 Action 阻塞 |
| 2 | `move_to_replan_pos_thresh` | 0.04m | 0.0m | 每次新位姿立刻更新目标 |
| 3 | `move_to_poll_sec` | 0.10s | 0.02s | 控制频率提到 50Hz |
| 4 | 远场 replan | cancel+重发 | 直接覆盖 | 不发 cancel，UR5 自动 blend |
| 5 | 近场锁定 | 8cm 锁定退出 | 持续跟到 grip | grip 阶段也要校验位姿 |
| 6 | `move_to_pose_jump_reject` | 0.08m | 0.30m | 允许正常物体移动 |

---

## 测试要点

- [ ]  物体静止时机械臂能否顺利到达
- [ ]  物体缓慢平移时机械臂是否实时跟随
- [ ]  突然把物体挪到远处，机械臂是否立刻改变方向追过去
- [ ]  机械臂接近物体后物体再移动，是否仍能更新目标
- [ ]  grip 阶段物体移动，机械臂是否还能感知