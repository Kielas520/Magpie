# moveit_ur_pkg — MoveIt2 UR 控制（备选方案）

## 概述

`moveit_ur_pkg` 是基于 **MoveIt2 + pymoveit2** 的 UR 机械臂控制方案，作为 ruckig_pkg 的备选后端。实现 `/execute_pose` ActionServer。

## 基础信息

| 项目 | 说明 |
|------|------|
| 构建类型 | `ament_python` |
| Python 依赖 | `pymoveit2` |
| ROS 依赖 | `rclpy`, `magpie_interfaces`, `geometry_msgs`, `tf2_ros` |
| 启动入口 | `ros2 run moveit_ur_pkg execute_pose_moveit_node` |

## 状态：**未完成**

`execute_pose_moveit_node.py` 存在明显的遗留问题：

1. **代码不完整** — `execute_callback` 方法中有一个未闭合的 `try` 块，`except Exception:` 前面缺少对应的 `try:` 语句，文件无法直接运行
2. **MoveIt 调用缺失** — 虽然导入了 `pymoveit2`，节点中并没有实际的 MoveIt 规划/执行逻辑，只是一个骨架
3. **无 launch 文件** — 没有提供 ROS 2 launch 配置

## 参数

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `planning_group` | `ur_manipulator` | MoveIt 规划组 |
| `base_frame` | `base_link` | 基座坐标系 |
| `ee_link` | `tool0` | 末端执行器连杆 |
| `joint_names` | UR5 6 关节名称 | 关节名称列表 |

## 依赖关系

需要预先启动：
- `ur_robot_driver` (UR 驱动)
- `ur_moveit_config` (MoveIt 配置)
- MoveIt2 服务就绪

## 三方案对比

| 方案 | 包 | 特点 | 状态 |
|------|-----|------|------|
| Ruckig | `ruckig_pkg` | Servo 模式 + 在线轨迹生成 | 可用 |
| Piper | `piper_control_pkg` | CAN 总线原生控制 | 可用 |
| MoveIt2 | `moveit_ur_pkg` | 完整运动规划 | 未完成 |
