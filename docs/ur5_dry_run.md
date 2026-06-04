# UR5 干运行闭环

启动完整管线 + UR5 驱动，但 IK 适配器不发送控制指令，仅计算目标关节角并等待手动示教到位。

## 启动

```bash
ros2 launch bringup full_pipeline_ur5_dry_run.launch.py robot_ip:=192.168.10.174
```

## 架构

```
Kinect → VLM → Tracking → ObjectPose → Kalman
                ↓
         action_executor
                ↓ /execute_pose
         ur5_ik_adapter_node  (dry_run=true)
                ↓ 发布          ↓ 监控
    /ur5_ik_adapter/target_joints   /joint_states
                ↓
          手动示教到位 → 返回成功 → 下一步
```

## 工作流程

### 终端 1: 启动全管线
```bash
ros2 launch bringup full_pipeline_ur5_dry_run.launch.py
```

### 终端 2: 监听目标关节角
```bash
ros2 topic echo /ur5_ik_adapter/target_joints
```

### 终端 3: 发送 VLM 指令
```bash
ros2 service call /vlm/task_command magpie_interfaces/srv/VlmCommand \
  "{command: '请抓取画面中的box'}"
```

### 操作步骤
1. VLM 识别物体 → action_executor 发起 moveTo
2. IK 适配器**打印目标关节角度（°）**并发布到 `/ur5_ik_adapter/target_joints`
3. **手动示教**：在 UR5 示教器上按 freedrive，拖机械臂到目标角度
4. 到位后（偏差 < 0.1rad ≈ 5.7°），IK 适配器**自动确认**，推进到 grip
5. grip 下探 → 新目标关节角 → 示教到位 → 自动推进 release
6. release 抬升 → 新目标关节角 → 示教到位 → 完成

### RViz 可视化
Add → By topic → `/object_pose_markers` 查看物体位姿 Marker。

## 参数

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `robot_ip` | `192.168.10.174` | UR5 控制柜 IP |
| `dry_run` | `true` | 干运行模式 |
| `monitor_joint_tolerance` | `0.1` | 关节到位容差 (rad) |
| `timeout_sec` | `60.0` | 手动示教超时 (s) |

## 与真机运行对比

| | dry_run | full_pipeline_ur5 |
|---|---|---|
| UR5 驱动 | ✓ (TF + joint) | ✓ |
| 感知管线 | ✓ | ✓ |
| IK 计算 | ✓ | ✓ |
| 发送控制指令 | ✗ | ✓ |
| 手动示教闭环 | ✓ | ✗ |
