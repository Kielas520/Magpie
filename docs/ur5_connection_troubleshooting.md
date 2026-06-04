# UR5 故障排查

## 环境

| 项目 | 值 |
|---|---|
| 机器人 | UR5 (CB3) |
| 固件 | 3.15.8.0 |
| 机器人 IP | 192.168.10.174 |
| ROS 版本 | Humble |

## 问题 1：无法连接机器人

### 现象
```
[ERROR] Failed to connect to robot on IP 192.168.10.174:30001
```

### 解决
```bash
ping -c 3 192.168.10.174
```
确认网段一致、网线插好。

## 问题 2：External Control URCap 未运行 / 配置包超时

### 现象
```
[FATAL] Could not get configuration package within timeout
```

### 解决
启用 `headless_mode:=true`（全管线启动已默认开启），跳过示教器 Play：

```bash
ros2 launch bringup full_pipeline_ur5.launch.py
```

断连恢复：
```bash
ros2 service call /io_and_status_controller/resend_robot_program std_srvs/srv/Trigger {}
```

## 问题 3：DRY RUN VLM 收到指令但 IK 不输出

### 现象
`ros2 topic echo /ur5_ik_adapter/target_joints` 没有数据，但 VLM 日志显示已收到指令。

### 原因
`action_executor` 的 visual servoing 循环需要 TF `base_link → right_arm_flange_link` 读取末端位姿，UR5 驱动未启动导致 TF 缺失，moveTo 第一步就静默失败。

### 解决
启动时带上 UR5 驱动（提供 TF + joint_states）：

```bash
ros2 launch bringup full_pipeline_ur5.launch.py dry_run:=true
```

## 问题 4：launch 文件 import 报错

### 现象
```
ModuleNotFoundError: No module named 'launch.ros_actions'
```

### 原因
ROS2 中正确导入是 `from launch_ros.actions import Node`（下划线），错误写成了 `launch.ros_actions`（点号）。

### 解决
修正 import 语句后重新编译。

## 问题 5：Azure Kinect 报错

### 现象
```
Invalid k4a_capture_t (nil)
capture_handle is not a valid handle
```

### 原因
Kinect USB 未连接或驱动异常。

### 解决
```bash
lsusb | grep -i kinect          # 检查设备
sudo rmmod uvcvideo && sudo modprobe uvcvideo   # 重启 USB 视频模块
```

如果无 Kinect，用干运行模式测试（不含相机）：
```bash
ros2 launch bringup full_pipeline_ur5.launch.py dry_run:=true
```

## 问题 6：键盘控制不响应

### 现象
`ros2 run keyboard_control_pkg keyboard_control_node` 启动后按键无效。

### 原因
- TF `base_link → tool0` 未就绪（需 UR5 驱动先跑起来）
- 或 `/execute_pose` Action Server 不存在（需 IK 适配器运行中）

### 解决
1. 确认 UR5 驱动和 IK 适配器已启动
2. 等待日志显示"初始位姿"和帮助菜单
3. 如持续显示"等待 TF"，检查 `ros2 topic list | grep joint_states`

## 问题 7：物体 RViz Marker 不显示

### 现象
RViz 中看不到物体球体和标签。

### 解决
1. Add → By topic → `/object_pose_markers`
2. Fixed Frame 设为 `base_link`
3. 确认 `/object_pose/predicted` 有数据：`ros2 topic echo /object_pose/predicted | head -20`

## 问题 8：干运行模式手动示教后不动

### 现象
手动拖臂到目标角度后，IK 适配器没有输出"到位"。

### 原因
- 关节偏差 > 0.1rad（5.7°）
- 或 UR5 在 freedrive 模式下 `/joint_states` 仍在更新，但角度未达到目标

### 解决
调大容差：
```bash
ros2 launch bringup full_pipeline_ur5.launch.py dry_run:=true
# 或在已运行中动态修改:
ros2 param set /ur5_ik_adapter_node monitor_joint_tolerance 0.15
```

## 问题 9：VLM API 无响应

### 现象
发 `/vlm/task_command` 后无反应。

### 解决
```bash
echo $TONGYI_API_KEY    # 确认 API Key 已配置
echo $ZHIPU_API_KEY
```

未配则在 `~/.bashrc` 或 conda activate 脚本中添加：
```bash
export TONGYI_API_KEY="sk-xxxxxxxx"
```

## 常用调试命令

```bash
# 节点
ros2 node list

# 话题
ros2 topic list | grep -E "object_pose|execute_pose|target_joints|joint_states"

# Action
ros2 action list

# 直接发 IK 目标（绕过 VLM）
ros2 action send_goal /execute_pose magpie_interfaces/action/ExecutePose "{
  target_pose: {
    header: {frame_id: 'base_link'},
    pose: {
      position: {x: 0.4, y: 0.0, z: 0.3},
      orientation: {x: 0.0, y: 0.707, z: 0.0, w: 0.707}
    }
  }
}"

# 看控制器状态
ros2 control list_controllers

# 看 TF
ros2 run tf2_tools view_frames
```
