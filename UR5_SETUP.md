# UR5 Full Pipeline 启动指南

## 环境

| 项目 | 值 |
|------|-----|
| UR5 控制柜 IP | `192.168.10.174` |
| External Control Host | `192.168.10.147:50002` |
| 夹爪 | Robotiq 2F-140 (140mm) |

## 一键启动

```bash
cd ~/synapath_ros_multimodal/synapath_ros_multimodal_control

# 1. 全管线 (UR driver + servo + ruckig + vision)
ros2 launch bringup full_pipeline_ur5.launch.py
```

## 测试手臂

```bash
# 2. 切到 servo 模式
ros2 service call /controller_manager/switch_controller controller_manager_msgs/srv/SwitchController \
  "{activate_controllers: [forward_position_controller], deactivate_controllers: [scaled_joint_trajectory_controller], strictness: 2}"

# 3. 交互式安全测试 (菜单操作)
python3 tools/test_ur5_safe.py --speed 20
```

**菜单说明:**

| 键 | 操作 |
|----|------|
| `1` | 读取当前 tool0 位姿 |
| `2` `3` | X ±5cm |
| `4` `5` | Y ±5cm |
| `6` `7` | Z ±3cm |
| `8` `9` | 夹爪 张开/闭合 |
| `s` | 调整速度 (1-100) |
| `x,y,z` | 自定义偏移 |
| `0` | 退出 |

## 仅读取 TCP 位姿

```bash
python3 tools/test_ur5_tcp.py
```

## 仅测试网络

```bash
ping -c 3 192.168.10.174
```

## 数据流

```
VLM bbox → tracking (CSRT) → object_pose (3D) → action_executor
                                                      ↓
                                              /execute_pose action
                                                      ↓
                                          execute_pose_action_node
                                                      ↓
                                              target_ee_pose (topic)
                                                      ↓
                                          ruckig_pose_trajectory_node
                                                      ↓
                                          /servo_node/delta_twist_cmds
                                                      ↓
                                              moveit_servo
                                                      ↓
                                  /forward_position_controller/commands
                                                      ↓
                                                    UR5
```

## 依赖

```bash
# ROS 系统包
xargs -a requirements_ros.txt sudo apt install -y

# Python 包
pip install -r requirements.txt

# compile
colcon build
```
