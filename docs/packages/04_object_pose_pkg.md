# object_pose_pkg — 3D 位姿估计

## 概述

`object_pose_pkg` 将 2D 追踪结果与深度图结合，**估算物体在机器人基座坐标系下的 3D 位姿**，并发布位姿消息和 TF 变换。

## 基础信息

| 项目 | 说明 |
|------|------|
| 构建类型 | `ament_python` |
| ROS 依赖 | `rclpy`, `sensor_msgs`, `geometry_msgs`, `tf2_ros`, `cv_bridge`, `message_filters`, `magpie_interfaces` |
| 启动入口 | `ros2 run object_pose_pkg object_pose_node` |

## 文件结构

```
object_pose_pkg/
├── object_pose_pkg/
│   ├── object_pose_node.py         # 主 ROS 节点 (ObjectPoseNode, ~350行)
│   ├── object_pose_algorithm.py    # 核心算法层（ROS 无关）
│   └── calibration_visualizer.py   # RViz 标定可视化节点
├── launch/
│   ├── full_pipeline.launch.py     # 全流程 launch
│   ├── kinect_system.launch.py     # Kinect + VLM 仿真验证
│   └── calibration_check.launch.py # 标定检查 RViz 可视化
└── json/                           # 手眼标定结果 JSON
```

## 核心节点：ObjectPoseNode

### 订阅
| 话题 | 类型 | 说明 |
|------|------|------|
| `/tracking/result` | `TrackingResult` | 追踪结果（2D bbox） |
| `/camera/depth/image_raw` | `sensor_msgs/Image` | 深度图像 |
| `/camera/depth/camera_info` | `sensor_msgs/CameraInfo` | 相机内参 |

### 发布
| 话题 | 类型 | 说明 |
|------|------|------|
| `/object_pose/target` | `ObjectPoseArray` | 所有物体在 base_link 下的 3D 位姿 |
| TF | `TransformStamped` | 每个物体作为 TF child frame 持续发布 |

## 数据流

```
1. /tracking/result + /camera/depth/image_raw 经 ApproximateTimeSynchronizer 同步
2. 从 bbox 提取中心点 (u, v)
3. 在 bbox 中心 ROI 区域提取深度值（取 30% 分位数，抗噪）
4. 使用相机内参反投影 (u,v,depth) → (X_cam, Y_cam, Z_cam)
5. 通过 TF 将相机系坐标转换到 base_frame（如 base_link）
6. 对位置做一阶低通滤波（alpha=0.3），减少抖动
7. 发布 ObjectPoseArray 到 /object_pose/target
8. 持续为每个物体发布 TF（parent=base_frame, child=物体名）
```

## 关键参数

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `depth_min` | 0.1 m | 有效深度下限 |
| `depth_max` | 5.0 m | 有效深度上限 |
| `position_smoothing_alpha` | 0.3 | 位置平滑系数（值越小越平滑） |
| `base_frame` | `base_link` | 目标位姿参考系 |
| `camera_frame` | `camera_link` | 相机坐标系 |
| `pose_cache_timeout` | 0.5 s | 物体超时从缓存剔除 |
| `depth_roi_shrink` | 0.4 | bbox 中心 ROI 缩放比例 |
| `object_tf_publish_rate` | 10.0 Hz | TF 发布频率 |
| `calibration_json` | "" | 手眼标定 JSON 路径 |
| `startup_warmup_sec` | 2.0 s | 启动预热时间 |

## 算法层 (`object_pose_algorithm.py`)

| 函数 | 功能 |
|------|------|
| `get_depth_in_bbox()` | 在 bbox 中心 ROI 提取深度，取 30% 分位数 |
| `deproject_to_3d()` | 像素坐标 + 深度 → 相机系 3D 点 |
| `smooth_position()` | 一阶低通滤波 |
| `update_object_cache()` | 更新/创建物体缓存 |
| `prune_timeout()` | 删除超时的旧物体 |

## 手眼标定

通过 `calibration_json` 参数指定 JSON 文件，节点启动时发布 `base_link → camera_link` 的静态 TF。

`calibration_visualizer.py` 会在 RViz 中绘制相机视锥和物体位置球体。

## 注意事项

- 深度图编码必须为 `16UC1` (mm) 或 `32FC1` (m)
- 必须收到 `/camera/depth/camera_info` 后才开始处理
- TF 树需存在 `camera_frame → base_frame` 的变换
