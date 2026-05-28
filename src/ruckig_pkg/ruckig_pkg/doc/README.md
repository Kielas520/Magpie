# Ruckig 轨迹规划工作空间

## 📋 项目简介

这是一个基于 [Ruckig](https://github.com/pantor/ruckig) 轨迹规划库的 ROS 2 工作空间，用于机械臂末端执行器（End-Effector）的平滑轨迹规划。该工作空间实现了6自由度（6DOF）的笛卡尔空间轨迹插值，支持位置和姿态的平滑过渡，并与 ROS 2 Servo 控制框架集成。

### 主要特性

- ✅ **6DOF 轨迹规划**：支持末端执行器的位置（x, y, z）和姿态（rx, ry, rz）同步规划
- ✅ **平滑过渡**：当新目标到达时，能够从当前执行状态平滑过渡到新目标
- ✅ **实时响应**：支持动态目标更新，无需等待当前轨迹完成即可开始新轨迹
- ✅ **TF 集成**：自动从 TF 树获取当前位姿，支持位置反馈校正
- ✅ **Servo 集成**：与 ROS 2 Servo 控制框架无缝集成，支持速度控制
- ✅ **UR 机器人支持**：提供 UR 机器人初始位姿设置节点
- ✅ **RViz 可视化**：提供完整的轨迹路径可视化支持

## 📁 工作空间结构

```
ruckig_ws/
├── src/
│   ├── ruckig_interfaces/          # ROS 2 接口包
│   │   └── action/
│   │       └── RobotTrajectory.action  # 轨迹规划 Action 定义
│   └── ruckig_pkg/                  # 主要功能包
│       ├── ruckig_pkg/
│       │   ├── ruckig_planner.py              # Ruckig 规划器核心算法
│       │   ├── ruckig_pose_trajectory_node.py # 轨迹规划 ROS 2 节点
│       │   ├── ur_init_pose_node.py           # UR 机器人初始位姿节点
│       │   └── ee_tf.py                       # 末端执行器 TF 工具
│       ├── launch/
│       │   ├── ruckig_pose_trajectory.launch.py  # 轨迹规划启动文件
│       │   └── ur_init_pose.launch.py            # UR 初始位姿启动文件
│       ├── scripts/                            # 测试脚本
│       └── doc/                                 # 文档目录
├── build/                        # 构建目录
├── install/                       # 安装目录
└── log/                          # 日志目录
```

## 🚀 安装与构建

### 系统要求

- **ROS 2**: Humble 或更高版本
- **Python**: 3.8+
- **依赖库**:
  - `ruckig` Python 库
  - `numpy`
  - `scipy`

### 安装依赖

```bash
# 安装 Python 依赖
pip3 install ruckig numpy scipy

# 安装 ROS 2 依赖（如果尚未安装）
sudo apt install ros-humble-geometry-msgs \
                 ros-humble-nav-msgs \
                 ros-humble-tf2-ros \
                 ros-humble-moveit-msgs \
                 ros-humble-moveit-ros-planning-interface
```

### 构建工作空间

```bash
# 1. 进入工作空间
cd ~/ruckig_ws

# 2. 安装依赖
rosdep update
rosdep install --from-paths src --ignore-src -r -y

# 3. 构建包
colcon build --symlink-install

# 4. Source 环境
source install/setup.bash
```

## 📖 使用方法

### 1. 启动轨迹规划节点

```bash
# 使用 launch 文件启动（推荐）
ros2 launch ruckig_pkg ruckig_pose_trajectory.launch.py

# 或直接运行节点
ros2 run ruckig_pkg ruckig_pose_trajectory_node
```

### 2. 发送目标位姿

节点启动后会自动从 TF 树获取初始位姿。然后可以通过以下方式发送目标位姿：

```bash
# 发送目标位姿
ros2 topic pub --once /target_ee_pose geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: 'base_link'}, \
   pose: {position: {x: 0.6, y: 0.1, z: 0.4}, \
          orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}}"
```

### 3. UR 机器人初始位姿设置

```bash
# 使用默认初始位姿
ros2 launch ruckig_pkg ur_init_pose.launch.py

# 自定义初始位姿
ros2 launch ruckig_pkg ur_init_pose.launch.py \
  target_pose.position.x:=-0.224 \
  target_pose.position.y:=0.652 \
  target_pose.position.z:=0.657
```

## 📡 ROS 2 接口

### 订阅话题（输入）

| 话题名称 | 消息类型 | 说明 |
|---------|---------|------|
| `/target_ee_pose` | `geometry_msgs/PoseStamped` | 目标末端执行器位姿（触发轨迹规划） |

### 发布话题（输出）

| 话题名称 | 消息类型 | 说明 |
|---------|---------|------|
| `/next_ee_pose` | `geometry_msgs/PoseStamped` | 下一个要执行的位姿点（按控制周期发布） |
| `/servo_node/delta_twist_cmds` | `geometry_msgs/TwistStamped` | Servo 速度控制命令 |
| `/interpolated_ee_trajectory_path` | `nav_msgs/Path` | 完整轨迹路径（用于 RViz 可视化） |

### Action 接口

| Action 名称 | Action 类型 | 说明 |
|------------|------------|------|
| `/robot_trajectory` | `ruckig_interfaces/RobotTrajectory` | 轨迹规划 Action（目标位姿、反馈、结果） |

## ⚙️ 参数配置

### 轨迹规划节点参数

节点支持以下参数（可在 launch 文件中配置）：

| 参数名 | 类型 | 默认值 | 说明 |
|-------|------|--------|------|
| `control_cycle` | double | 0.001 | 控制周期（秒），默认 1ms (1000Hz) |
| `base_frame` | string | 'base_link' | 基础坐标系名称 |
| `ee_frame` | string | 'tool0' | 末端执行器坐标系名称 |
| `servo_frame_id` | string | 'base_link' | Servo 控制命令的 frame_id |
| `max_velocity` | double[] | [5.0, 5.0, 5.0, 5.0, 5.0, 5.0] | 最大速度限制 [vx, vy, vz, vrx, vry, vrz] |
| `max_acceleration` | double[] | [3.0, 3.0, 3.0, 3.0, 3.0, 3.0] | 最大加速度限制 [ax, ay, az, arx, ary, arz] |
| `max_jerk` | double[] | [6.0, 6.0, 6.0, 6.0, 6.0, 6.0] | 最大加加速度（Jerk）限制 |
| `use_axis_angle` | bool | false | 是否使用轴角表示（false 则使用欧拉角） |
| `enable_position_feedback` | bool | false | 是否启用位置反馈（定期从TF读取真实位姿校正累积误差） |
| `position_feedback_rate` | double | 10.0 | 位置反馈频率（Hz） |
| `velocity_scale_factor` | double | 2.8 | 速度缩放因子，用于放大/缩小Ruckig输出的速度 |

### 参数配置示例

在 launch 文件中修改参数：

```python
parameters=[{
    'max_velocity': [3.0, 3.0, 3.0, 3.0, 3.0, 3.0],
    'max_acceleration': [1.0, 1.0, 1.0, 1.0, 1.0, 1.0],
    'max_jerk': [0.5, 0.5, 0.5, 0.5, 0.5, 0.5],
    'control_cycle': 0.01,
    'velocity_scale_factor': 1.0,
}]
```

## 🎯 工作原理

### 系统架构

工作空间采用分层架构设计：

```
┌─────────────────────────────────────┐
│   ROS 2 Node (通信层)                │
│   - 订阅/发布 ROS 消息                │
│   - 消息格式转换                      │
│   - 参数管理                         │
└──────────────┬──────────────────────┘
               │ 调用
               ▼
┌─────────────────────────────────────┐
│   RuckigPlanner (算法层)            │
│   - 核心算法逻辑                      │
│   - 独立于 ROS                        │
│   - 可测试、可复用                    │
└─────────────────────────────────────┘
```

### 工作流程

1. **初始化**：节点启动后，从 TF 树获取初始位姿并初始化 Ruckig 规划器
2. **目标接收**：当收到 `/target_ee_pose` 时：
   - 使用当前实际执行状态（位置、速度、加速度）作为新轨迹起点
   - 立即开始规划新轨迹
   - 实现平滑过渡，无突变
3. **轨迹生成**：使用 Ruckig 算法生成平滑的6DOF轨迹
4. **实时发布**：按控制周期发布轨迹点到 `/next_ee_pose` 和 Servo 速度命令
5. **位置反馈**（可选）：定期从 TF 读取真实位姿，校正累积误差

### 平滑过渡机制

- 当新目标到达时，节点会立即从当前位置开始转向，无需等待当前轨迹完成
- 使用当前执行状态的速度和加速度，确保平滑连接
- 支持在轨迹执行过程中动态更新目标

## 📊 RViz 可视化

在 RViz 中添加以下显示项：

1. **轨迹路径**：订阅 `/interpolated_ee_trajectory_path` 话题（类型：`nav_msgs/Path`）
2. **当前位姿**：订阅 `/next_ee_pose` 话题（类型：`geometry_msgs/PoseStamped`）

## 💡 使用技巧

### 速度缩放因子

`velocity_scale_factor` 参数用于调整 Ruckig 输出的速度大小。如果发现机器人运动过慢或过快，可以调整此参数：

- 增大值：提高运动速度
- 减小值：降低运动速度

### 位置反馈

启用 `enable_position_feedback` 可以在轨迹执行过程中定期从 TF 读取真实位姿，校正累积误差。这对于长时间运行或需要高精度的场景特别有用。

### 动态目标更新

支持在轨迹执行过程中发送新目标。新轨迹会立即开始，旧轨迹会被替换，实现平滑过渡。

## 🐛 故障排除

### 问题：无法获取初始位姿

**错误信息**：`等待初始 TF (base_link -> tool0)...`

**解决方法**：
1. 确保 TF 树中存在从 `base_frame` 到 `ee_frame` 的变换
2. 检查坐标系名称是否正确
3. 使用 `ros2 run tf2_ros tf2_echo base_link tool0` 验证 TF 变换

### 问题：轨迹计算错误

**可能原因**：
- 目标位姿超出速度/加速度/加加速度限制
- 起始位姿和目标位姿距离过大
- 参数设置不合理

**解决方法**：
- 检查并调整 `max_velocity`、`max_acceleration`、`max_jerk` 参数
- 确保目标位姿在合理范围内
- 查看节点日志获取详细错误信息

### 问题：Servo 控制不响应

**可能原因**：
- Servo 节点未启动
- frame_id 不匹配
- 速度命令频率过低

**解决方法**：
1. 确保 Servo 节点正在运行
2. 检查 `servo_frame_id` 参数是否正确
3. 确保 `control_cycle` 设置合理（建议 ≤ 0.01s）

## 📝 完整使用示例

### 示例 1：基本轨迹规划

```bash
# 1. 启动轨迹规划节点
ros2 launch ruckig_pkg ruckig_pose_trajectory.launch.py

# 2. 发送目标位姿1
ros2 topic pub --once /target_ee_pose geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: 'base_link'}, \
   pose: {position: {x: 0.6, y: 0.1, z: 0.4}, \
          orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}}"

# 3. 在轨迹执行过程中发送目标位姿2（会立即转向）
ros2 topic pub --once /target_ee_pose geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: 'base_link'}, \
   pose: {position: {x: 0.4, y: -0.1, z: 0.35}, \
          orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}}"
```

### 示例 2：UR 机器人初始化

```bash
# 1. 启动 UR 机器人驱动和 MoveIt
# （根据你的具体配置）

# 2. 设置初始位姿
ros2 launch ruckig_pkg ur_init_pose.launch.py

# 3. 启动轨迹规划节点
ros2 launch ruckig_pkg ruckig_pose_trajectory.launch.py
```

## 📚 相关资源

- [Ruckig 官方文档](https://github.com/pantor/ruckig)
- [ROS 2 文档](https://docs.ros.org/en/humble/)
- [MoveIt 2 文档](https://moveit.picknik.ai/)
- [ROS 2 Servo 文档](https://ros-planning.github.io/moveit_tutorials/doc/servo/servo_tutorial.html)

## 📄 许可证

Apache-2.0

## 👤 维护者

- oscar (happydrones123@gmail.com)

## 🤝 贡献

欢迎提交 Issue 和 Pull Request！

