# 机械臂控制原理

从概念到代码，详解本项目如何让机械臂动起来。

## 笛卡尔空间 vs 关节空间

```
笛卡尔空间 (末端位姿):  x=0.5, y=-0.1, z=0.3, 朝向=朝下
关节空间 (电机角度):    joint1=30°, joint2=-45°, ..., joint6=90°
```

类比：伸手拿杯子想的是"右前方 30cm"(笛卡尔)，不会想"肩转 15°、肘转 42°"(关节)。

## 正运动学 (FK) 与逆运动学 (IK)

**正运动学 (FK)**：6 个关节角 → 末端位姿 (**唯一解**)
**逆运动学 (IK)**：末端位姿 → 6 个关节角 (**通常多解**)

本项目里谁做 IK：
- **Piper**: `piper_sdk.C_PiperInterface_V2` 在 `EndPoseCtrl()` 内部做 IK (黑盒)
- **UR5**: UR5 控制器内置解析解 IK，`moveL()` 内部完成 (~1ms)

## Piper 控制链路

```
ROS 2 节点 (Python)
  │ EndPoseCtrl(x, y, z, rx, ry, rz)
  ▼
Piper SDK (C++ 库)
  │ IK 求解 → 6 个关节角度
  ▼
Piper 电机驱动器固件 (CAN 总线)
  │ PID 跟踪 → 转动电机
  ▼
物理机械臂
```

## CAN 总线

Piper 通过 CAN 总线通信。上位机通过 USB-CAN 适配器连接，`piper_sdk` 封装了所有 CAN 操作：

| SDK 方法 | 作用 |
|----------|------|
| `EndPoseCtrl(x,y,z,rx,ry,rz)` | IK + CAN 发送目标位姿 |
| `JointCtrl(j1,...,j6)` | 直接 CAN 发送关节角 (归零用) |
| `GetArmJointMsgs()` | CAN 读取当前关节角 |
| `GetArmEndPoseMsgs()` | CAN 读取后 FK 算出末端位姿 |
| `GripperCtrl(angle, effort)` | CAN 发送夹爪指令 |
| `EnableArm(7)` | CAN 广播使能 (6 关节 + 夹爪) |

motion_status、ctrl_mode、err_code 都由固件回报，你的代码只能**轮询读取**，不能直接修改。

## 目标位姿如何生成

`global_planner_pkg` 中的位姿生成逻辑 (原 `action_executor_pkg` 演进而来):

```python
target.pose.position.x = obj_pose.x + move_to_x_offset    # -0.05
target.pose.position.y = obj_pose.y + move_to_y_offset    # +0.02
target.pose.position.z = obj_pose.z + move_to_z_offset    # +0.22 (上方悬停)
target.pose.orientation = ee_down_orientation             # 固定朝下四元数
```

物体 3D 位置来源: VLM → 2D bbox → tracking → bbox 底部 1/3 区域 + 深度图 → 反投影 → TF 到 base_link

**朝向固定**：夹爪垂直向下，不根据物体真实朝向调整。foundationpose_pkg 能输出真实 6-DoF 朝向，但尚未集成。

## moveTo 视觉伺服

```
while 未超时:
  ① 查询物体当前位姿 (过滤跳变 >0.08m)
  ② 查询末端当前位置 (TF)
  ③ 计算 XY 距离

  远场 (XY > 0.08m):
    → 非阻塞发目标位姿
    → 物体位移 >0.04m → 取消旧目标，重新发送
    → 继续循环

  近场 (XY < 0.08m 或 Z 足够近):
    → 锁定最后可信位姿
    → 发送最终悬停位姿 → 结束
```

## UR5 (RTDE) 方案对比

| 特性 | Piper | UR5 RTDE |
|------|-------|----------|
| IK 在哪 | piper_sdk 内部 | UR5 控制器内置 |
| 轨迹规划 | Piper 固件 | UR5 梯形 profile |
| 通信 | CAN 总线 | Ethernet TCP:30004 |
| 中途改目标 | 取消 + 重新发送 | `stopL()` + 重新 `moveL()` |

## 单位换算

| 量 | ROS 2 (SI) | Piper SDK | 换算 |
|----|-----------|-----------|------|
| 位置 | 米 (m) | 0.001mm | SDK = ROS × 1,000,000 |
| 角度 | 弧度 (rad) | 毫度 | SDK = ROS × 180,000/π |

## 完整控制流

```
用户: "抓红色杯子"
  → VLM: 识别 → 2D bbox
  → Tracking: 持续更新 bbox
  → Object Pose: 2D + 深度图 → 3D XYZ
  → Kalman: 平滑预测
  → Global Planner: 状态机 (GOHOME→IDLE→MOVING→GRIPPING→RELEASING)
    → /arm_cmd (Topic, mode=goto/mode=track) → UR5 RTDE / Piper SDK
      → IK → 轨迹 → 电机 → 末端到达
```
