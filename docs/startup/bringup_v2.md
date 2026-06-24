# global_planner 新架构启动指南（已归档）

> **此文档内容已合并到 `bringup.md`**。v2 (Topic 驱动) 现在是唯一的启动架构。
>
> 请参考主启动指南 [`bringup.md`](bringup.md)。
> 架构设计见 [`new_planner_design.md`](../design/new_planner_design.md)。

## 历史

本指南原为 v2 (Topic 驱动，无 ROS Action) 启动文档。v1 旧架构 (`action_executor_pkg` + ROS Action) 已被完全取代。
v1/v2 双版本已合并为单一版本：`full_pipeline_ur5.launch.py` 即 Topic 驱动架构。
