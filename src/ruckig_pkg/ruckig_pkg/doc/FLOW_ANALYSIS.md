# 代码流程分析

## 当前实现流程

### 1. 话题接收层 (`target_pose_callback`)
```
/target_ee_pose (PoseStamped)
    ↓
pose_to_6dof() → target_6dof [x, y, z, rx, ry, rz]
    ↓
确定起始位姿 start_6dof（从多个来源选择）
    ↓
添加到 input_queue
```

### 2. 轨迹计算层 (`process_trajectory`)
```
从 input_queue 取出任务
    ↓
调用 planner.calculate_trajectory(start, target)
    ↓
调用 planner.sample_trajectory(trajectory)
    ↓
转换为 PoseStamped
    ↓
添加到 output_queue
```

### 3. 轨迹发布层 (`publish_next_point`)
```
从 output_queue 取出点
    ↓
发布到 /next_ee_pose
    ↓
更新当前状态 (current_position, velocity, acceleration)
```

## 核心接口

### 通信层 → 算法层
- `planner.calculate_trajectory(start_position, start_velocity, start_acceleration, target_position, ...)`
- `planner.sample_trajectory(trajectory_wrapper, time_step)`
- `planner.get_trajectory_state_at_time(trajectory_wrapper, time)`
- `planner.get_trajectory_duration(trajectory_wrapper)`

### 数据转换
- `pose_to_6dof(pose)` - PoseStamped → [x, y, z, rx, ry, rz]
- `dof6_to_pose(dof6, frame_id)` - [x, y, z, rx, ry, rz] → PoseStamped

## 问题点

1. **`target_pose_callback` 太复杂**（200+行）
   - 起始位姿确定逻辑重复
   - 多个来源选择逻辑可以简化

2. **`process_trajectory` 有冗余**
   - 参数验证可以删除（算法层会处理）
   - 错误处理可以简化

3. **`publish_next_point` 状态更新复杂**
   - 可以从轨迹获取状态，但逻辑可以简化

## 简化建议

1. 简化起始位姿确定：只保留最基础的逻辑
2. 删除参数验证：算法层会抛出清晰的错误
3. 简化状态更新：只更新位置，速度和加速度可以简化

