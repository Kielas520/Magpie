# FAQ — 项目理解自检

## Q1: 从"抓红色杯子"到机械臂开始动，依次经过哪些包？

```
用户指令 (文字)
  → vlm_engine_pkg: 拍照 + 调大模型 → JSON {acts, objs}
       │
       ├─→ tracking_pkg: 取 objs 的 2D bbox，启动 CSRT 追踪
       │      │
       │      └─→ object_pose_pkg: 2D bbox + 深度图 + 相机内参
       │             → 反投影 → TF 变换 → base_link 下 3D 坐标
       │             → /object_pose/target
       │
        └─→ global_planner_pkg: 状态机解析 acts[]，按序执行
               状态机: GOHOME → IDLE → MOVING → GRIPPING → RELEASING
               moveTo → 50Hz servoL 跟踪 + 稳定检测 → 约束圆触发 grip
               grip   → 四阶段闭环: 下探 → 夹紧 → 检测 → 抬升
               release → 张开 + 抬升
```

**注意:** VLM 输出的 JSON 只有 2D 像素 bbox (`[x1,y1,x2,y2]`)，不是 3D 位置。真实 3D 坐标由 object_pose_pkg 用深度图 + 追踪框反投影算出。

## Q2: `/arm_cmd` Topic 由谁订阅？

`ur_rtde_control_pkg` — UR5 RTDE 直连。`mode=goto` 通过 `moveL()` 调用 UR5 控制器内置 IK，`mode=track` 通过 `servoL()` 实现 50Hz 实时位姿流。TCP:30004 500Hz 反馈。

## Q3: 谁在做 IK？

UR5 控制器内置解析解 IK。`ur_rtde_controller_node` 调用 `rtde_control.moveL()`，IK 在 UR5 控制器内部完成 (~1ms)，ROS 2 节点只传入笛卡尔末端位姿。

```
ROS 2 节点 (Python)
  │ EndPoseCtrl(0.5, -0.1, 0.3, rx, ry, rz)  / moveL(pose, speed, accel)
  ▼
SDK / RTDE 库 (C++/C)
  │ IK 求解 → 6 个关节角度
  ▼
电机驱动器固件 (CAN / Ethernet)
  │ PID 跟踪 → 转动电机
  ▼
物理机械臂
```

## Q4: moveTo 的远场/近场逻辑？

判断条件 (满足任一进入近场):

```python
xy_dist = sqrt((ee_x - obj_x)² + (ee_y - obj_y)²)
near_z  = ee_z <= (obj_z + 0.10)       # move_to_lock_z_margin

if xy_dist < 0.08 or near_z:           # move_to_lock_xy_thresh = 0.08m
    → 近场锁定 → 不再更新目标 → 走完最后一小段

else:
    → 远场追踪 → 持续更新目标位姿
    → 物体位移 > 0.04m → 取消旧目标，重新发送新目标 (动态重规划)
```

**为什么分两个阶段？** 远场物体可能还在运动 (追踪框漂移)，需持续调整。近场末端已足够近，继续调整会因抖动导致反复修正，反而抓不准。这是"视觉伺服 → 盲抓"切换策略。

## Q5: object_pose_pkg 输出几 DoF？如何换 6-DoF？

当前输出 **3-DoF** (XYZ)，朝向固定为 identity 四元数 `(0,0,0,1)`。`foundationpose_pkg` 能输出真实 6-DoF 位姿，但需：

1. 独立部署 FoundationPose ZMQ 推理服务 (Docker, TRT engine)
2. 放置 `.obj` 网格文件到 `meshes/` 目录
3. 完整的端到端替换尚未完成 (代码中有 TODO 注释)

## Q6: 夹爪如何控制？

`global_planner_pkg` 通过 `/gripper` Topic 控制 `robotiq_2f140_node`（Modbus RTU 串口），已集成在 `full_pipeline_ur5.launch.py` 中。

## Q7: RTDE 连接失败怎么排查？

1. `ping <robot_ip>` — 网络通不通
2. UR5 Polyscope 中确认 External Control 已打开，端口 30004
3. 固件版本 >= 5.9，RTDE 协议版本匹配
4. 检查 `ros2 topic list | grep arm_cmd` 确认 Topic 已注册

## Q9: 第一次上真机注意事项？

## Q8: `/object_pose/target` 没数据如何排查？(从下游往上游)

```bash
# 1. 确认订阅者在线
ros2 node info /object_pose_node

# 2. 上游第一站: /tracking/result 有没有数据
ros2 topic echo /tracking/result

# 3. 上游第二站: 相机是否正常
ros2 topic hz /camera/color/image_raw
ros2 topic hz /camera/depth/image_raw

# 4. 深度编码检查
ros2 topic echo /camera/depth/image_raw --once | grep encoding
# 必须 32FC1，否则 object_pose_algorithm 返回 depth_m=0

# 5. 相机内参
ros2 topic echo /camera/depth/camera_info
# fx/fy/cx/cy 必须非零

# 6. TF 树完整性
ros2 run tf2_tools view_frames
# 确认 camera_base → base_link 链存在

# 7. VLM 是否输出了 objs
ros2 service call /vlm/task_command magpie_interfaces/srv/VlmCommand \
  "{command: 'test'}"
```

## Q9: 第一次上真机注意事项？

- 确认急停按钮释放
- 确认 RTDE 连接正常 (`ros2 topic list | grep arm_cmd`)
- 确认夹爪串口已接 (`ls /dev/ttyUSB0`)
- 先 `rtde_speed:=0.1` 低速测试再调高速度
- 机械臂工作范围内无障碍物

## Q10: RTDE 反馈的状态信息在哪里？

RTDE 反馈通过 `rtde_receiver` 实时获取：关节角度、末端位姿、TCP 力、数字 IO 状态等。`ur_rtde_controller_node` 在 500Hz 循环中读取并发布 TF。状态信息无法由 ROS 节点直接修改，由 UR5 控制器固件控制。

## Q11: `/preset_pose` 话题被谁消费？

**无人消费**。`vlm_engine_pkg` 发布 `"grasp_pose"` 字符串后紧跟 `time.sleep(2)` — 硬编码等待，无确认机制。这是一个设计未完成的 topic，在 V2 架构中已被 `/executor/task_json` 取代。

## Q12: moveOut / clean / handOver 能用吗？

**尚未实现**。VLM 可能输出这些动作类型，但 `global_planner` 只会 warn + skip。当前仅支持 `moveTo`、`grip`、`release`。
