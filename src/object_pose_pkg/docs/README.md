# object_pose_pkg

3D 位姿估计 — 将 2D 追踪结果与深度图结合，估算物体在机器人基座坐标系下的 3D 位姿，发布位姿消息和 TF 变换。

## Overview

`object_pose_pkg` 是整个感知链路的位姿输出层。它同步接收 `TrackingResult` + 深度图，通过 bbox 底部 1/3 ROI 提取深度值 (可配置分位数抗噪, 默认 10%)，使用相机内参反投影到 3D 相机系，再通过 TF 转换到 `base_link`。对位置做一阶低通滤波 (alpha=0.3) 减少抖动，按物体名维护缓存并定期剔除超时物体 (0.5s)。

## Dependencies

- ROS: `rclpy`, `sensor_msgs`, `geometry_msgs`, `tf2_ros`, `cv_bridge`, `message_filters`, `magpie_interfaces`
- Python: `numpy`, `cv2`

## Interfaces

| Topic/Service | Type | Direction | Description |
|---------------|------|-----------|-------------|
| `/tracking/result` | `TrackingResult` | Sub | 追踪结果 (2D bbox) |
| `/camera/depth/image_raw` | `sensor_msgs/Image` | Sub | 深度图像 |
| `/camera/depth/camera_info` | `sensor_msgs/CameraInfo` | Sub | 相机内参 |
| `/object_pose/target` | `ObjectPoseArray` | Pub | 所有物体在 base_link 下的 3D 位姿 |
| TF | `TransformStamped` | Pub | 每个物体作为 TF child frame |

## 完整数据流

```
相机 (RGB-D)
  ├─ /color/image_raw → vlm_engine_pkg → /tracking/start → tracking_pkg
  ├─ /depth/image_raw → object_pose_pkg ← /tracking/result
  └─ /depth/camera_info ─────────────────↗

object_pose_pkg:
  1. bbox 底部 1/3 区域取 depth_percentile 分位数深度, 反投影点=底部 ROI 中心
  2. deproject_to_3d: X=(u-cx)*d/fx, Y=(v-cy)*d/fy, Z=d
  3. TF camera_frame → base_link
  4. 一阶低通滤波 (alpha=0.3)
  5. prune_timeout → 组装 ObjectPoseArray → /object_pose/target
  6. 持续发布 TF (parent=base_link, child=物体名)

/object_pose/target → kalman_predictor → /object_pose/predicted → action_executor
```

## Usage

```bash
ros2 run object_pose_pkg object_pose_node
ros2 run object_pose_pkg object_pose_node \
  --ros-args -p base_frame:=base_link -p position_smoothing_alpha:=0.2
```

Full pipeline: `ros2 launch object_pose_pkg full_pipeline.launch.py`

## Key Parameters

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `depth_min` | 0.1 m | 有效深度下限 |
| `depth_max` | 5.0 m | 有效深度上限 |
| `position_smoothing_alpha` | 0.3 | 平滑系数 (越小越平滑) |
| `base_frame` | `base_link` | 目标位姿参考系 |
| `camera_frame` | `camera_link` | 相机坐标系 |
| `pose_cache_timeout` | 0.5 s | 物体超时剔除 |
| `depth_roi_shrink` | 0.4 | bbox 水平 ROI 缩放比例 |
| `depth_percentile` | 10.0 | 深度分位数 (0-100, 越小越靠物体前表面) |
| `object_tf_publish_rate` | 10.0 Hz | TF 发布频率 |

## 算法层函数

| 函数 | 功能 |
|------|------|
| `get_depth_in_bbox()` | bbox 底部 1/3 ROI 提取深度，返回 (depth, u_proj, v_proj) |
| `deproject_to_3d()` | 像素坐标 + 深度 → 相机系 3D 点 |
| `smooth_position()` | 一阶低通滤波 |
| `update_object_cache()` | 更新/创建物体缓存 |
| `prune_timeout()` | 删除超时旧物体 |

## Key Files

```
object_pose_pkg/
├── object_pose_pkg/
│   ├── object_pose_node.py         # 主 ROS 节点
│   ├── object_pose_algorithm.py    # 核心算法层 (ROS 无关)
│   └── calibration_visualizer.py   # RViz 标定可视化
├── launch/
│   ├── full_pipeline.launch.py     # 全流程 launch
│   └── calibration_check.launch.py
└── json/                            # 手眼标定结果 JSON

## Notes

- 深度图编码必须为 `16UC1` (mm) 或 `32FC1` (m)
- 必须收到 `/camera/depth/camera_info` 后才开始处理
- TF 树需存在 `camera_frame → base_frame` 的变换
