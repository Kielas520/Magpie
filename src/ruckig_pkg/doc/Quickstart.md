# Ruckig Package - 机械臂末端位姿轨迹规划包

## 📋 简介

`ruckig_pkg` 是一个基于 [Ruckig](https://github.com/pantor/ruckig) 轨迹规划库的 ROS 2 包，用于机械臂末端执行器（End-Effector）的平滑轨迹规划。该包实现了6自由度（6DOF）的笛卡尔空间轨迹插值，支持位置和姿态的平滑过渡。

### 主要特性

- ✅ **6DOF 轨迹规划**：支持末端执行器的位置（x, y, z）和姿态（rx, ry, rz）同步规划
- ✅ **平滑过渡**：当新目标到达时，能够从当前执行状态平滑过渡到新目标
- ✅ **实时响应**：支持动态目标更新，无需等待当前轨迹完成即可开始新轨迹
- ✅ **多种姿态表示**：支持欧拉角和轴角两种姿态表示方式
- ✅ **RViz 可视化**：提供完整的轨迹路径可视化支持

## 📁 文件结构

```
ruckig_pkg/
├── ruckig_pkg/
│   ├── __init__.py
│   ├── Ruckig_planner.py              # Ruckig 规划器算法核心文件
│   ├── ruckig_pose_trajectory_node.py # 机械臂末端路径规划 ROS 2 节点
│   └── test_publisher.py              # 测试发布节点
├── launch/
│   └── ruckig_pose_trajectory.launch.py  # 机械臂末端路径规划启动文件
├── scripts/
│   └── send_ee_poses_sequence.sh      # 发送位姿序列的测试脚本
├── doc/
│   └── Quickstart.md                  # 本文档
└── package.xml
```

### 核心文件说明

- **`Ruckig_planner.py`**：Ruckig 规划器算法核心文件，包含轨迹插值的核心逻辑
- **`ruckig_pose_trajectory_node.py`**：ROS 2 节点，处理 ROS 消息通信和轨迹规划
- **`ruckig_pose_trajectory.launch.py`**：启动文件，配置节点参数

## 🚀 安装与构建

### 依赖要求

- ROS 2 Humble（或其他 ROS 2 发行版）
- Python 3.8+
- `ruckig` Python 库
- `numpy`

### 构建步骤

```bash
# 1. 进入工作空间
cd ~/ruckig_ws

# 2. 构建包
colcon build --packages-select ruckig_pkg

# 3. Source 环境
source install/setup.bash
```

## 📖 使用方法

### 1. 启动节点

```bash
# 使用 launch 文件启动（推荐）
ros2 launch ruckig_pkg ruckig_pose_trajectory.launch.py

# 或直接运行节点
ros2 run ruckig_pkg ruckig_pose_trajectory_node
```

### 2. 发送当前位姿

在开始规划之前，需要先发送一次当前末端执行器位姿：

```bash
ros2 topic pub --once /curr_ee_pose geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: 'base_link'}, \
   pose: {position: {x: 0.5, y: 0.0, z: 0.3}, \
          orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}}"
```

### 3. 发送目标位姿

发送目标位姿，节点会自动规划平滑轨迹：

```bash
ros2 topic pub --once /target_ee_pose geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: 'base_link'}, \
   pose: {position: {x: 0.6, y: 0.1, z: 0.4}, \
          orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}}"
```

### 4. 使用测试脚本

```bash

ros2 run tf2_ros tf2_echo base_link tool0

```bash
# 确保已 source 环境
source install/setup.bash

# 运行测试脚本
bash scripts/send_ee_poses_sequence.sh
```

## 📡 ROS 2 话题

### 订阅话题（输入）

| 话题名称 | 消息类型 | 说明 |
|---------|---------|------|
| `/curr_ee_pose` | `geometry_msgs/PoseStamped` | 当前末端执行器位姿（用于初始化） |
| `/target_ee_pose` | `geometry_msgs/PoseStamped` | 目标末端执行器位姿（触发轨迹规划） |

### 发布话题（输出）

| 话题名称 | 消息类型 | 说明 |
|---------|---------|------|
| `/next_ee_pose` | `geometry_msgs/PoseStamped` | 下一个要执行的位姿点（按控制周期发布） |
| `/interpolated_ee_trajectory` | `geometry_msgs/PoseStamped` | 插值后的轨迹点（调试用） |
| `/interpolated_ee_trajectory_path` | `nav_msgs/Path` | 完整轨迹路径（用于 RViz 可视化） |
| `/output_queue_status` | `std_msgs/Int32` | 输出队列状态（队列中剩余点数） |

## 🔧 ROS 2 服务

| 服务名称 | 服务类型 | 说明 |
|---------|---------|------|
| `/clear_output_queue` | `std_srvs/Empty` | 清空输出队列和路径历史 |

## ⚙️ 参数配置

节点支持以下参数（可在 launch 文件中配置）：

| 参数名 | 类型 | 默认值 | 说明 |
|-------|------|--------|------|
| `dof` | int | 6 | 自由度（固定为6：x, y, z, rx, ry, rz） |
| `max_velocity` | double[] | [1.0, 1.0, 1.0, 1.0, 1.0, 1.0] | 最大速度限制 [vx, vy, vz, vrx, vry, vrz] |
| `max_acceleration` | double[] | [5.0, 5.0, 5.0, 5.0, 5.0, 5.0] | 最大加速度限制 [ax, ay, az, arx, ary, arz] |
| `max_jerk` | double[] | [10.0, 10.0, 10.0, 10.0, 10.0, 10.0] | 最大加加速度（Jerk）限制 |
| `control_cycle` | double | 0.01 | 控制周期（秒），默认 10ms (100Hz) |
| `max_output_queue_size` | int | 1000 | 输出队列最大长度 |
| `use_axis_angle` | bool | false | 是否使用轴角表示（false 则使用欧拉角） |
| `base_frame` | string | 'base_link' | 基础坐标系名称 |
| `ee_frame` | string | 'tool0' | 末端执行器坐标系名称 |

### 参数配置示例

在 launch 文件中修改参数：

```python
parameters=[{
    'dof': 6,
    'max_velocity': [3.0, 3.0, 3.0, 3.0, 3.0, 3.0],
    'max_acceleration': [1.0, 1.0, 1.0, 1.0, 1.0, 1.0],
    'max_jerk': [0.5, 0.5, 0.5, 0.5, 0.5, 0.5],
    'control_cycle': 0.01,
    'use_axis_angle': False,
}]
```

## 🔍 查询当前机械臂末端姿态

使用 TF2 查询当前末端执行器位姿：

```bash
ros2 run tf2_ros tf2_echo base_link tool0
```

## 📊 RViz 可视化

在 RViz 中添加以下显示项：

1. **轨迹路径**：订阅 `/interpolated_ee_trajectory_path` 话题（类型：`nav_msgs/Path`）
2. **当前位姿**：订阅 `/next_ee_pose` 话题（类型：`geometry_msgs/PoseStamped`）

## 🎯 工作原理

1. **初始化**：节点启动后，等待接收 `/curr_ee_pose` 设置初始位姿
2. **目标接收**：当收到 `/target_ee_pose` 时：
   - 使用当前实际执行状态（位置、速度、加速度）作为新轨迹起点
   - 清空旧队列，立即开始规划新轨迹
   - 实现平滑过渡，无突变
3. **轨迹生成**：使用 Ruckig 算法生成平滑的6DOF轨迹
4. **实时发布**：按控制周期发布轨迹点到 `/next_ee_pose`

## 💡 使用技巧

### 平滑过渡

- 当新目标到达时，节点会立即从当前位置开始转向，无需等待当前轨迹完成
- 使用当前执行状态的速度和加速度，确保平滑连接

### 动态目标更新

- 支持在轨迹执行过程中发送新目标
- 新轨迹会立即开始，旧轨迹会被替换

### 路径可视化

- 所有历史路径都会保留在 RViz 中显示
- 新路径生成时不会重置历史路径

## 🐛 故障排除

### 问题：无法确定起始位姿

**错误信息**：`无法确定起始位姿：输出队列为空、未接收到 /curr_ee_pose...`

**解决方法**：
1. 先发送一次 `/curr_ee_pose` 设置初始位姿
2. 或确保 TF 树中存在从 `base_link` 到 `tool0` 的变换

### 问题：轨迹计算错误

**可能原因**：
- 目标位姿超出速度/加速度/加加速度限制
- 起始位姿和目标位姿距离过大
- 参数设置不合理

**解决方法**：
- 检查并调整 `max_velocity`、`max_acceleration`、`max_jerk` 参数
- 确保目标位姿在合理范围内

## 📝 示例

### 完整使用流程

```bash
# 1. 启动节点
ros2 launch ruckig_pkg ruckig_pose_trajectory.launch.py

# 2. 设置初始位姿
ros2 topic pub --once /curr_ee_pose geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: 'base_link'}, \
   pose: {position: {x: 0.5, y: 0.0, z: 0.3}, \
          orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}}"

# 3. 发送目标位姿1
ros2 topic pub --once /target_ee_pose geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: 'base_link'}, \
   pose: {position: {x: 0.6, y: 0.1, z: 0.4}, \
          orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}}"

# 4. 在轨迹执行过程中发送目标位姿2（会立即转向）
ros2 topic pub --once /target_ee_pose geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: 'base_link'}, \
   pose: {position: {x: 0.4, y: -0.1, z: 0.35}, \
          orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}}"
```

## 📚 相关资源

- [Ruckig 官方文档](https://github.com/pantor/ruckig)
- [ROS 2 文档](https://docs.ros.org/en/humble/)

## 📄 许可证

Apache-2.0

## 👤 维护者

- oscar (happydrones123@gmail.com)
