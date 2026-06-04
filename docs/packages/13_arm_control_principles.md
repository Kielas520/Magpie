# 机械臂控制原理详解

> 写给刚接触机械臂控制的人。本文不预设任何机器人学基础，从概念到代码，一步一步说明这个项目到底是怎么让机械臂动起来的。

---

## 一、两个空间：笛卡尔空间 vs 关节空间

先理解最核心的概念——**同一个目标，可以用两种方式描述**：

```
【笛卡尔空间（末端位姿）】           【关节空间（电机角度）】
在 base_link 坐标系下，             6 个关节各自转多少度：
末端应该在什么位置、什么朝向

   x=0.5  y=-0.1  z=0.3            joint1=30°  joint2=-45°
   朝向: 四元数或欧拉角                joint3=60°  joint4=-30°
                                    joint5=-15°  joint6=90°
```

> **类比**：你伸手去拿杯子，大脑想的是"杯子在桌子右前方 30 厘米处"（笛卡尔空间），不会去想"肩关节转 15 度、肘关节转 42 度"（关节空间）。

---

## 二、正运动学与逆运动学

### 正运动学 (Forward Kinematics, FK)

已知 6 个关节角度 → 算出末端在哪里、什么朝向。

```
[30°, -45°, 60°, -30°, -15°, 90°]  → FK →  末端在 (0.5, -0.1, 0.3)
```

**正运动学有唯一解**——一组关节角只对应一个末端位姿。

### 逆运动学 (Inverse Kinematics, IK)

已知末端目标位姿 → 反算出 6 个关节各自转多少度。

```
我想要末端在 (0.5, -0.1, 0.3), 朝向朝下  → IK →  [30°, -45°, 60°, -30°, -15°, 90°]
```

**逆运动学通常有多组解**——同一个末端位姿，机械臂可以用"肘部朝上"或"肘部朝下"等不同姿势达到。

---

## 三、这个项目里的实现：谁在做 IK？

### Piper 真实机械臂

**不是你写的代码在做 IK，是 Piper SDK 的黑盒在做。**

`piper_control_node.py` 的核心调用：

```python
# 你只传末端的 x, y, z, rx, ry, rz（笛卡尔空间）
self._piper.EndPoseCtrl(x, y, z, rx, ry, rz)
#                       ↑            ↑
#                    位置（米）    姿态（欧拉角）
```

`EndPoseCtrl` 是 `C_PiperInterface_V2`（一个编译好的 C++ 库）的方法，它内部会：
1. 做逆运动学求解，算出 6 个关节角度
2. 通过 CAN 总线把目标角度发给 6 个电机驱动器的 Firmware
3. 电机自带底层 PID 控制，自己完成角度跟踪

**CAN 总线只负责"传指令"和"读反馈"，不涉及 IK 计算。**

```
ROS 2 节点 (Python)
  │ EndPoseCtrl(0.5, -0.1, 0.3, 0, 90°, 0)
  ▼
Piper SDK (C++ 库)
  │ IK 求解 → 6 个关节角度
  ▼
Piper Firmware (CAN 总线)
  │ 发给 6 个电机驱动器
  ▼
电机执行，位置反馈通过 CAN 返回
```

### 仿真模式

`sim_piper_node.py` 自己用纯 Python 写了一个 IK 求解器——阻尼最小二乘法（DLS）+ 数值雅可比矩阵。这只用于 RViz 仿真，不需要真机和 CAN 总线。

---

## 四、CAN 总线到底传什么？

CAN（Controller Area Network）是一种工业现场总线协议。在 Piper 机械臂里：

```
[上位机 (你的 ROS 2 节点)]
        │
    USB 转 CAN 适配器
        │
    CAN 总线 (两根线: CAN_H, CAN_L)
        │
┌───────┼───────┬───────┬───────┬───────┬───────┬───────┐
│ 关节1  │ 关节2 │ 关节3 │ 关节4 │ 关节5 │ 关节6 │ 夹爪  │
│ 驱动器 │ 驱动器│ 驱动器│ 驱动器│ 驱动器│ 驱动器│ 驱动器│
└───────┴───────┴───────┴───────┴───────┴───────┴───────┘
```

你的 ROS 2 节点不直接操作 CAN——`piper_sdk.C_PiperInterface_V2` 封装了一切：

| SDK 方法 | 你传入的 | SDK 实际做的 |
|----------|----------|--------------|
| `EndPoseCtrl(x,y,z,rx,ry,rz)` | 笛卡尔空间末端位姿 | IK + CAN 发送目标给所有电机 |
| `JointCtrl(j1,...,j6)` | 6 个关节角度 | 直接 CAN 发送（用于归零） |
| `GetArmJointMsgs()` | 无 | CAN 读取 6 个电机的实际角度 |
| `GetArmEndPoseMsgs()` | 无 | CAN 读取后做 FK 算出末端位姿 |
| `GripperCtrl(angle,effort)` | 夹爪开合角度 | CAN 发送给夹爪电机 |
| `EnableArm(7)` | 0x07（使能 6 关节 + 夹爪） | CAN 广播使能指令 |

---

## 五、目标位姿是怎么算出来的

这是 `action_executor_pkg` 做的事情。关键在于 `atomic_actions.py` 里的 `_build_move_to_hover_pose`：

```python
def _build_move_to_hover_pose(node, object_pose_in_base):
    target = PoseStamped()
    target.header.frame_id = "base_link"

    # 位置 = 物体位置 + 固定偏移（单位：米）
    target.pose.position.x = 物体_X + node.move_to_x_offset   # 默认 -0.05 (往自己这边偏)
    target.pose.position.y = 物体_Y + node.move_to_y_offset   # 默认 +0.02
    target.pose.position.z = 物体_Z + node.move_to_height_offset  # 默认 +0.12 (物体上方 12cm)

    # 姿态 = 写死的常量，不是算出来的
    target.pose.orientation.x = ox  # 默认 0.500
    target.pose.orientation.y = oy  # 默认 0.691
    target.pose.orientation.z = oz  # 默认 0.433
    target.pose.orientation.w = ow  # 默认 0.291
    return target
```

### 物体位置从哪来

```
用户说"抓红色杯子"
  → VLM 识别出红色杯子，返回 2D 框 [x,y,w,h]
  → tracking_pkg 持续跟踪这个 2D 框
  → object_pose_pkg 取 bbox 中心点 + 深度图 → 反投影得到 3D 坐标
  → 通过 TF 变换到 base_link 坐标系
  → 发布到 /object_pose/target
  → action_executor 读取这个 3D 坐标
```

### 姿态为什么是写死的

机械臂末端有一个固定"朝下"的姿态——夹爪垂直向下对着桌面，这是抓取最自然的姿势。这个姿态用四元数表示，作为参数 `ee_down_orientation` 配置。

**当前方案不根据物体朝向动态调整末端姿态。** foundationpose_pkg 理论上能输出物体的真实 6-DoF 朝向，但还没用上——代码里有 TODO 说后续替换。

---

## 六、moveTo 的运动闭环（视觉伺服）

`execute_move_to()` 在 `atomic_actions.py` 中实现了一个**视觉伺服闭环**：

```
while 还没超时:
    ① 向 object_pose_pkg 查询物体当前位置
    ② 过滤掉跳变过大的位姿（防噪声）
    ③ 通过 TF 查询末端当前位置
    ④ 计算末端与物体的 XY 距离

    远场 (XY > 8cm)：
      ├─ 非阻塞发送目标位姿到 /execute_pose
      ├─ 物体位置变化 > 4cm → 取消旧目标，重新发送
      └─ 继续循环

    近场 (XY < 8cm 或 Z 足够低)：
      ├─ 锁定物体的最后一个可信位姿
      ├─ 取消正在执行的运动
      ├─ 发送最终悬停位姿
      └─ 结束循环
```

**关键点**：机械臂一边移动，一边更新目标——因为物体可能被别人移动，或者追踪框在漂移。当末端足够靠近物体时，锁定最终位姿不再更新，避免最后一刻抖动。

---

## 七、Ruckig 方案（UR 机械臂）的差异

UR 机械臂不用 Piper SDK，控制方式不同：

```
action_executor → /execute_pose (PoseStamped)
    │
    ▼
execute_pose_action_node (桥接)
    │
    ▼ 发布 PoseStamped
ruckig_position_node (Ruckig 在线轨迹生成)
    │
    ▼ 插值出每秒 100 次的速度指令 TwistStamped
UR Servo (forward_position_controller)
    │
    ▼
UR 驱动 → 物理机械臂
```

### Ruckig 做了什么

Ruckig 是一个**在线轨迹生成器**——你告诉它"末端要从当前位姿运动到目标位姿"，它会：

1. 在线计算一条满足速度/加速度/急动度约束的平滑轨迹
2. 每个控制周期（默认 0.01 秒）输出当前位置和速度
3. 速度指令发给 UR 的 Servo 控制器
4. 如果在运动中收到新目标，它会无缝切换到新轨迹（`ruckig.update` 的可重入特性）

**对比**：

| 特性 | Piper + EndPoseCtrl | UR + Ruckig |
|------|---------------------|-------------|
| IK 在哪做 | Piper SDK 内部黑盒 | Ruckig 是纯笛卡尔空间，IK 在 UR 驱动/控制器里做 |
| 轨迹规划 | Firmware 自带的 | Ruckig（你控制的，参数可调） |
| 速度曲线 | Piper 固件决定 | Ruckig 参数可调（max_velocity 等） |
| 中途改目标 | 不支持（需取消再发） | 支持在线重规划 |

---

## 八、Grip 动作的细节

```python
def execute_grip(node, object_name):
    # 1. 先张开放松
    发送 /gripper Bool(False) → 夹爪打开

    # 2. 下探：取 locked_pose（moveTo 阶段锁定的物体位姿）
    目标位置 = 物体位置，但 Z = 物体Z - 0.13m (比物体低 13cm)
    姿态 = 保持当前末端姿态（通过 TF 查 base_link→right_arm_flange_link）
    调 /execute_pose 执行下探

    # 3. 闭合夹爪
    发送 /gripper Bool(True) → 夹爪闭合

    # 4. 抬升
    目标位置 = 当前位置，Z += 随机 0.05~0.1m
    调 /execute_pose 执行抬升
```

> 为什么抬升是随机的？可能是为了演示效果，或者避免抬升到固定的不安全高度。

---

## 九、单位换算速查

整个系统里涉及三套单位体系：

| 量 | ROS 2 (SI 单位) | Piper SDK (原始单位) | 换算 |
|----|-----------------|---------------------|------|
| 位置 | 米 (m) | 0.001 毫米 | SDK = ROS × 1,000,000 |
| 角度 | 弧度 (rad) | 毫度 (millidegree) | SDK = ROS × 180,000/π |
| 夹爪位置 | 米 (m) | 0.001 毫米 | 同上 |
| 夹爪力 | N/m | 0.001 N/m | SDK = ROS × 1000 |

节点里的转换常量：
```python
M_TO_MM1000   = 1_000_000      # 米 → 0.001mm
RAD_TO_MDEG   = 180_000 / π    # 弧度 → 毫度
MM1000_TO_M   = 1 / 1_000_000  # 反向
MDEG_TO_RAD   = π / 180_000    # 反向
```

---

## 十、总结：完整的控制数据流

```
① 用户: "抓红色杯子"
      │
② VLM: 识别 → 2D bbox
      │
③ 追踪: 持续更新 2D bbox
      │
④ 位姿: 2D + 深度图 → 3D XYZ (朝向固定)
      │
⑤ 动作执行:
      moveTo: 用视觉伺服跟踪物体位姿
              → 算出目标位姿 = 物体位姿 + 固定偏移 (姿态写死)
              → /execute_pose
      │
⑥ [Piper 路径]                [UR 路径]
      Piper SDK                    Ruckig 轨迹生成
      → IK 求解(黑盒)              → 速度指令
      → CAN → 电机驱动            → UR Servo → 电机
      │
⑦ 电机带动机械臂 → 末端到目标
```
