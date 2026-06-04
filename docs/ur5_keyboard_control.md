# UR5 键盘控制

## 启动

### 方式一：独立 launch（驱动+IK+键盘一起启动）

```bash
ros2 launch bringup ur5_keyboard_control.launch.py robot_ip:=192.168.10.174
```

### 方式二：全管线已启动，单独开键盘

```bash
# 默认步长
ros2 run keyboard_control_pkg keyboard_control_node

# 自定义步长
ros2 run keyboard_control_pkg keyboard_control_node \
  --ros-args -p linear_step:=0.01 -p angular_step:=0.03
```

参数：

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `robot_ip` | `192.168.10.174` | UR5 控制柜 IP |
| `ur_type` | `ur5` | UR 型号 |
| `linear_step` | `0.02` | 平移步长 (m) |
| `angular_step` | `0.05` | 旋转步长 (rad) |

## 按键

| 键 | 动作 | 方向 |
|----|------|------|
| `W` / `S` | ±X | 前 / 后 |
| `A` / `D` | ±Y | 左 / 右 |
| `Q` / `E` | ±Z | 上 / 下 |
| `U` / `O` | ±Yaw | 偏航 |
| `I` / `K` | ±Pitch | 俯仰 |
| `J` / `L` | ±Roll | 横滚 |
| `R` | 重读当前 TF 位姿 | |
| `H` | 打印帮助 | |
| `Ctrl+C` | 退出 | |

## 架构

```
键盘 (keyboard_control_node)
  ↓ 步进修改 Cartesian 位姿
  ↓ ActionClient: /execute_pose
ur5_ik_adapter_node
  ↓ numerical IK (~0.1ms)
  ↓ ActionClient: /scaled_joint_trajectory_controller/follow_joint_trajectory
UR5
```

- 每次按键触发一次 `/execute_pose` Action goal（非阻塞）
- `ur5_ik_adapter_node` 自动 IK → 关节轨迹执行
- 初始位姿从 TF `base_link → tool0` 读取
- 需先启动 UR 驱动（launch 文件已包含）

## 仅启动驱动+IK（不用键盘）

```bash
ros2 launch ur_robot_driver ur_control.launch.py \
  ur_type:=ur5 robot_ip:=192.168.10.174 headless_mode:=true

ros2 run ruckig_pkg ur5_ik_adapter_node
```

## 测试关节轨迹

```bash
ros2 launch ur_robot_driver test_scaled_joint_trajectory_controller.launch.py
```

## 测试 Cartesian 目标

```bash
ros2 action send_goal /execute_pose magpie_interfaces/action/ExecutePose "{
  target_pose: {
    header: {frame_id: 'base_link'},
    pose: {
      position: {x: 0.4, y: 0.0, z: 0.3},
      orientation: {x: 0.0, y: 0.707, z: 0.0, w: 0.707}
    }
  }
}"
```
