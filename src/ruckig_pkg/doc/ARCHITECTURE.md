# 架构设计文档

## 目标架构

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

## 实现检查

### ✅ 算法层 (`ruckig_planner.py`)

**职责：**
- ✅ 核心算法逻辑（Ruckig轨迹计算）
- ✅ 独立于ROS（无ROS依赖）
- ✅ 可测试、可复用

**检查项：**
- ✅ **无ROS依赖**：只导入 `numpy`, `ruckig`, `time`, `queue`, `threading`
- ✅ **提供接口**：
  - `calculate_trajectory()` - 计算轨迹
  - `sample_trajectory()` - 采样轨迹点
  - `get_trajectory_state_at_time()` - 获取指定时刻的状态
  - `get_trajectory_duration()` - 获取轨迹持续时间
- ✅ **封装Ruckig库**：所有对 `ruckig` 库的直接调用都在算法层内部

**文件位置：** `src/ruckig_pkg/ruckig_pkg/ruckig_planner.py`

### ✅ ROS通信层 (`ruckig_pose_trajectory_node.py`)

**职责：**
- ✅ 订阅/发布ROS消息
- ✅ 消息格式转换（ROS <-> 算法）
- ✅ 参数管理

**检查项：**
- ✅ **ROS消息处理**：
  - 订阅：`/curr_ee_pose`, `/target_ee_pose`
  - 发布：`/next_ee_pose`, `/interpolated_ee_trajectory`, `/interpolated_ee_trajectory_path`, `/output_queue_status`
  - 服务：`/clear_output_queue`
- ✅ **消息格式转换**：
  - `pose_to_6dof()` - PoseStamped → [x, y, z, rx, ry, rz]
  - `dof6_to_pose()` - [x, y, z, rx, ry, rz] → PoseStamped
  - `quaternion_to_euler()` / `quaternion_to_axis_angle()` - 四元数转换
- ✅ **参数管理**：所有ROS参数通过 `declare_parameter()` 和 `get_parameter()` 管理
- ✅ **调用算法层**：
  - 使用 `self.planner.calculate_trajectory()` 计算轨迹
  - 使用 `self.planner.sample_trajectory()` 采样轨迹点
  - 使用 `self.planner.get_trajectory_state_at_time()` 获取轨迹状态
  - 使用 `self.planner.get_trajectory_duration()` 获取轨迹持续时间
- ✅ **无直接Ruckig调用**：不再直接使用 `InputParameter`, `OutputParameter`, `Trajectory`, `Result` 等

**文件位置：** `src/ruckig_pkg/ruckig_pkg/ruckig_pose_trajectory_node.py`

## 分层验证

### 1. 依赖关系检查

**算法层依赖：**
```python
# ruckig_planner.py
import numpy as np
import ruckig
from ruckig import InputParameter, OutputParameter, Trajectory, Ruckig, Result
# ✅ 无ROS依赖
```

**通信层依赖：**
```python
# ruckig_pose_trajectory_node.py
import rclpy
from rclpy.node import Node
# ... ROS相关导入
from ruckig_pkg.ruckig_planner import RuckigPlanner  # ✅ 只依赖算法层
# ✅ 不直接导入 ruckig 库
```

### 2. 接口调用检查

**通信层调用算法层：**
- ✅ `self.planner = RuckigPlanner(...)` - 初始化
- ✅ `self.planner.calculate_trajectory(...)` - 计算轨迹
- ✅ `self.planner.sample_trajectory(...)` - 采样轨迹
- ✅ `self.planner.get_trajectory_state_at_time(...)` - 获取状态
- ✅ `self.planner.get_trajectory_duration(...)` - 获取持续时间

### 3. 职责分离检查

**算法层职责：**
- ✅ 轨迹计算逻辑
- ✅ Ruckig库封装
- ✅ 轨迹采样和状态查询

**通信层职责：**
- ✅ ROS消息订阅/发布
- ✅ 消息格式转换（ROS ↔ 算法）
- ✅ 参数管理
- ✅ 队列管理
- ✅ 路径可视化

## 重构改进

### 1. 轨迹对象封装

**问题**：通信层直接存储和访问 Ruckig `Trajectory` 对象，暴露了内部实现。

**解决方案**：
- 在算法层添加 `TrajectoryWrapper` 类，封装 `Trajectory` 对象
- 算法层方法返回 `TrajectoryWrapper` 而不是原始 `Trajectory`
- 通信层通过算法层接口访问轨迹，不直接操作内部对象

**代码示例**：
```python
# 算法层
class TrajectoryWrapper:
    """封装 Trajectory 对象，提供统一接口"""
    def __init__(self, trajectory, dof):
        self._trajectory = trajectory
        # ...
    
    @property
    def duration(self):
        return self._trajectory.duration
    
    def at_time(self, time):
        return self._trajectory.at_time(time)

# 算法层方法返回 TrajectoryWrapper
def calculate_trajectory(...):
    # ...
    return TrajectoryWrapper(trajectory, self.dof)
```

### 2. 接口清晰化

**改进**：
- 所有算法层方法都使用 `TrajectoryWrapper` 作为参数
- 通信层不感知 `TrajectoryWrapper` 的存在，只通过算法层接口使用
- 算法层完全封装了 Ruckig 库的实现细节

## 结论

✅ **架构实现完整且优化**

1. **算法层完全独立**：
   - `ruckig_planner.py` 不依赖ROS
   - 封装了 Ruckig 库的所有细节
   - 提供清晰的接口（`calculate_trajectory`, `sample_trajectory`, `get_trajectory_state_at_time`, `get_trajectory_duration`）
   - 使用 `TrajectoryWrapper` 隐藏内部实现

2. **通信层正确调用**：
   - `ruckig_pose_trajectory_node.py` 只通过算法层接口调用
   - 不直接使用 Ruckig 库的任何类或方法
   - 不感知 `TrajectoryWrapper` 的内部实现

3. **职责清晰分离**：
   - 算法层：核心算法逻辑，独立于ROS
   - 通信层：ROS消息处理、格式转换、参数管理

4. **接口设计合理**：
   - 算法层提供清晰的接口
   - 使用包装类隐藏实现细节
   - 通信层与算法层完全解耦

## 文件结构

```
ruckig_pkg/
├── ruckig_pkg/
│   ├── ruckig_planner.py          # 算法层：核心算法逻辑，独立于ROS
│   │   ├── TrajectoryWrapper      # 轨迹包装类（封装实现细节）
│   │   └── RuckigPlanner          # 轨迹规划器主类
│   └── ruckig_pose_trajectory_node.py  # 通信层：ROS消息处理
└── ARCHITECTURE.md                 # 本文档
```

## 使用示例

### 算法层独立使用（不依赖ROS）

```python
from ruckig_pkg.ruckig_planner import RuckigPlanner

# 创建规划器
planner = RuckigPlanner(
    dof=6,
    control_period=0.01,
    max_velocity=[1.0, 1.0, 1.0, 1.0, 1.0, 1.0],
    max_acceleration=[5.0, 5.0, 5.0, 5.0, 5.0, 5.0],
    max_jerk=[10.0, 10.0, 10.0, 10.0, 10.0, 10.0]
)

# 计算轨迹
trajectory = planner.calculate_trajectory(
    start_position=[0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    start_velocity=[0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    start_acceleration=[0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    target_position=[0.5, 0.1, 0.3, 0.0, 0.0, 0.0]
)

# 采样轨迹点
points = planner.sample_trajectory(trajectory, time_step=0.01)

# 获取指定时刻的状态
state = planner.get_trajectory_state_at_time(trajectory, time=0.5)
```

### 通信层使用（ROS节点）

```python
# 在 ROS 节点中
self.planner = RuckigPlanner(...)  # 初始化算法层

# 计算轨迹（通过算法层接口）
trajectory = self.planner.calculate_trajectory(...)

# 采样轨迹点（通过算法层接口）
points = self.planner.sample_trajectory(trajectory, self.control_cycle)

# 获取轨迹状态（通过算法层接口）
state = self.planner.get_trajectory_state_at_time(trajectory, elapsed_time)
```

