# 归档文档索引

Magpie 项目经历了三个主要架构阶段，按时间线归档于此。

---

## v1 — Action 系统 (2026-05)

**架构**: ROS Action 嵌套（`/action_executor/execute` → `/execute_pose`），CSRT 跟踪，同步阻塞。

**废弃原因**: Action 三层握手延迟高，级联阻塞严重影响实时跟踪。

| 文件 | 日期 | 内容 |
|------|------|------|
| [2026-05-26.md](v1-action-system/2026-05-26.md) | 05-26 | Kalman 预测器接入，全通道使用 predicted |
| [2026-05-28.md](v1-action-system/2026-05-28.md) | 05-28 | Kalman 预测器集成完成，上机验证清单 |

---

## v2 — Topic 规划器 + OSTrack 跟踪 + 沿轴分解 (2026-06)

**架构**: 纯 Topic 通信替代 Action，5 状态机（GOHOME→IDLE→MOVING→GRIPPING→RELEASING）。
跟踪用 OSTrack-256，位姿用深度投影，约束圆→沿轴分解，工作空间 ConvexHull 限位。

**废弃原因**: 深度投影精度有限，沿轴分解参数模型已被 v3 双轴 6D 抓取替代。

### 设计文档

| 文件 | 日期 | 内容 |
|------|------|------|
| [new_planner_design.md](v2-planner-tracking/new_planner_design.md) | 06-08 | Topic 驱动架构原始设计（Action→Topic，Z 轴漏斗） |
| [object_pose_design.md](v2-planner-tracking/object_pose_design.md) | 06-04 | 2D bbox + 深度 → 3D 位姿估算管线 |
| [ostrack_migration.md](v2-planner-tracking/ostrack_migration.md) | 06-05 | CSRT → OSTrack-256 迁移方案 |
| [global_planner_new_params.md](v2-planner-tracking/global_planner_new_params.md) | 06-23 | 沿轴分解参数方案（约束圆→1D 沿轴距离） |

### 问题分析

| 文件 | 日期 | 内容 |
|------|------|------|
| [csrt_tracking_issues.md](v2-planner-tracking/csrt_tracking_issues.md) | 06-05 | CSRT 跟踪缺陷（光照、遮挡、旋转） |
| [tracking_defect_analysis.md](v2-planner-tracking/tracking_defect_analysis.md) | 06-04 | Action 嵌套架构根源分析 |
| [objpose_z_offset_investigation.md](v2-planner-tracking/objpose_z_offset_investigation.md) | — | 深度测量 Z 偏差溯源 |
| [camera_latency_debug.md](v2-planner-tracking/camera_latency_debug.md) | 06-25 | DDS + position_smoothing_alpha 延迟优化 |
| [laggingbug.md](v2-planner-tracking/laggingbug.md) | 06-25 | 系统 I/O 降速修复 |
| [global_planner_issues_rev2.md](v2-planner-tracking/global_planner_issues_rev2.md) | 06-23 | v2 已知缺陷跟踪（全部已修复） |
| [package_audit_all.md](v2-planner-tracking/package_audit_all.md) | 06-08 | 全功能包审计报告 |

### 开发日志

| 文件 | 日期 | 内容 |
|------|------|------|
| [2026-06-03.md](v2-planner-tracking/2026-06-03.md) | 06-03 | 接续 v1 归档 |
| [2026-06-04.md](v2-planner-tracking/2026-06-04.md) | 06-04 | object_pose 深度采样算法修复（底部 1/3 ROI + 分位数） |
| [2026-06-07.md](v2-planner-tracking/2026-06-07.md) | 06-07 | RobotController 参考实现 |
| [2026-06-08.md](v2-planner-tracking/2026-06-08.md) | 06-08 | 包重命名 global_executer → global_planner |
| [2026-06-09.md](v2-planner-tracking/2026-06-09.md) | 06-09 | 工作空间凸包可视化 + 跟踪测试节点 |
| [2026-06-10.md](v2-planner-tracking/2026-06-10.md) | 06-10 | OSTrack 批处理 + 3D 质心算法优化 |
| [2026-06-11.md](v2-planner-tracking/2026-06-11.md) | 06-11 | 3D 凸包安全约束 + 动态姿态对齐 + 卡尔曼停止 |

---

## v3 — FoundationPose 6D + 双轴架构 (2026-06/07)

**架构**: FoundationPose Coordinator（SAM-HQ→Hunyuan3D→FP→Cutie），
Kalman 15D 双源 EKF（FP 6D + Cutie 3D 融合），global_planner 双轴 6D 抓取。

### 设计文档

| 文件 | 日期 | 内容 |
|------|------|------|
| [IMPLEMENTATION_PLAN.md](v3-foundationpose-6d/IMPLEMENTATION_PLAN.md) | 07-08 | FoundationPose 集成实现计划（全部已实现） |
| [foundationpose_coordinator.md](v3-foundationpose-6d/foundationpose_coordinator.md) | 07-07 | Coordinator 节点设计（SAM-HQ→FP→Cutie 首帧管线） |
| [foundationpose_cutie_pipeline.md](v3-foundationpose-6d/foundationpose_cutie_pipeline.md) | 07-08 | Cutie VOS + FP 跟踪管线设计 |
| [foundationpose_samhq_integration.md](v3-foundationpose-6d/foundationpose_samhq_integration.md) | 07-07 | SAM-HQ 分割集成方案 |
| [hunyuan3d_integration.md](v3-foundationpose-6d/hunyuan3d_integration.md) | 07-08 | Hunyuan3D 网格生成 + 缓存集成 |
| [kalman6d_rewrite.md](v3-foundationpose-6d/kalman6d_rewrite.md) | 07-09 | 12D → 15D 双源 EKF 重写计划 |
| [global_planner_for_foundationpose6D.md](v3-foundationpose-6d/global_planner_for_foundationpose6D.md) | 07-08 | Planner 适配 FP 6D 动态抓取轴 |
| [global_planner_grasp_refactor.md](v3-foundationpose-6d/global_planner_grasp_refactor.md) | 07-09 | 抓取逻辑重构原始设计（被双轴架构替代） |
| [grasp_feasibility.md](v3-foundationpose-6d/grasp_feasibility.md) | 07-09 | 抓取可行性检查（mesh 截面 vs gripper_width） |
| [fp_depth_png_optimization.md](v3-foundationpose-6d/fp_depth_png_optimization.md) | 07-10 | FP depth 传输 PNG 压缩优化 (base64 50ms→19ms, 已实现) |
| [foundationpose_plusplus_migration.md](v3-foundationpose-6d/foundationpose_plusplus_migration.md) | — | FP++ 迁移分析（未实施，作为参考保留） |

---

## 演变小结

```
v1 (2026-05)           v2 (2026-06)              v3 (2026-06/07)
Action 嵌套              Topic 状态机               Topic 状态机 (不变)
CSRT 跟踪              → OSTrack 跟踪             → Cutie + FP 6D
深度投影                 深度投影                    FP register + track_one
6D CV Kalman            6D CV Kalman              → 15D 双源 EKF
Z 轴漏斗                沿轴分解                   → 双轴 6D 抓取 + 凸包投影
—                       —                         VLM 异步化
—                       —                         FP/Cutie/Kalman 停服链路
```
