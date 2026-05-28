# ruckig_interfaces

ROS 2 Action Interface 包，定义了 Ruckig 轨迹规划相关的 Action 接口。

## 包含的 Action

### RobotTrajectory.action
用于机器人轨迹规划的动作接口。

**Goal（目标）：**
- `target_pose`: 目标位姿 (geometry_msgs/PoseStamped)
- `max_velocity`: 最大速度限制 (geometry_msgs/Twist)
- `max_acceleration`: 最大加速度限制 (geometry_msgs/Twist)

**Result（结果）：**
- `success`: 执行是否成功 (bool)
- `error_message`: 错误信息 (string)

**Feedback（反馈）：**
- `current_pose`: 当前位姿 (geometry_msgs/PoseStamped)
- `progress`: 完成百分比 0.0-1.0 (float64)
- `time_remaining`: 剩余时间（秒）(float64)

## 构建

```bash
cd /home/oscar/ruckig_ws
colcon build --packages-select ruckig_interfaces
source install/setup.bash
```

## 在其他包中使用

在 `package.xml` 中添加依赖：

```xml
<depend>ruckig_interfaces</depend>
```

在 Python 代码中导入：

```python
from ruckig_interfaces.action import RobotTrajectory
```

