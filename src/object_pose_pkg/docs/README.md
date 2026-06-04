# object_pose_pkg

本软件包用于将 2D 跟踪结果与深度图结合，估算物体在机器人基座坐标系下的 3D 位姿，并输出对象位姿消息与对应 TF 变换。

## 目录结构

- `object_pose_algorithm.py`
  - 核心算法层 / 业务逻辑层
  - 负责深度 ROI 提取、2D->3D 反投影、位置平滑与失效剔除

- `object_pose_node.py`
  - ROS 封装层 / 节点接口层
  - 负责 ROS 话题订阅/发布、消息同步、TF 变换、参数配置与节点运行逻辑

## 设计理念

本包将功能分为：

1. 算法层负责纯数据计算，保持与 ROS 依赖分离，便于单元测试和复用；
2. 节点层负责与 ROS 体系交互、参数解析、TF 管理与消息发布。

## 主要功能

- 从 `TrackingResult` 提取物体 2D bbox 中心，并在深度图中计算鲁棒深度。
- 使用相机内参将像素坐标反投影为相机系 3D 点。
- 将相机系点通过 TF 转换到 `base_frame`（缺省 `base_link`）。
- 对物体位置做一阶低通滤波，减少抖动。
- 发布 `ObjectPoseArray` 到 `/object_pose/target`。
- 为每个物体持续发布 TF，保持 TF 树中的动态变换可查询。

## ROS 接口

### 订阅

- `/tracking/result` (`magpie_interfaces/msg/TrackingResult`)
- `/camera/depth/image_raw` (`sensor_msgs/msg/Image`)
- `/camera/depth/camera_info` (`sensor_msgs/msg/CameraInfo`)

### 发布

- `/object_pose/target` (`magpie_interfaces/msg/ObjectPoseArray`)
- `/object_debug` (`sensor_msgs/msg/Image`)  
  - 目前在节点代码中保留发布接口，实际逻辑尚未补充。
- TF：每个物体子坐标系，父坐标系为 `base_frame`

## 关键参数

可通过 ROS 参数调整节点行为：

- `depth_min` (double, default `0.1`)
  - 有效深度下限（单位 m）。
- `depth_max` (double, default `5.0`)
  - 有效深度上限（单位 m）。
- `position_smoothing_alpha` (double, default `0.3`)
  - 位置平滑系数，范围 `[0,1]`，值越小越平滑。
- `base_frame` (string, default `base_link`)
  - 目标位姿输出参考系。
- `camera_frame` (string, default `camera_link`)
  - 默认相机坐标系名称；若深度图带有 `frame_id`，会优先使用深度图中的 frame。
- `pose_cache_timeout` (double, default `0.5`)
  - 物体超过该时间未更新则从缓存中剔除，避免发布已消失物体。
- `depth_roi_shrink` (double, default `0.4`)
  - bbox 中心 ROI 缩放比例，越小越聚焦中心区域深度。
- `object_tf_publish_rate` (double, default `10.0`)
  - 对已缓存物体持续发布 TF 的频率。
- `startup_warmup_sec` (double, default `2.0`)
  - 启动预热时间，避免初始阶段误报警告。

## 算法层说明

`object_pose_algorithm.py` 中包含：

- `get_depth_in_bbox(...)`
  - 在 bbox 中心 ROI 提取深度值，取 30% 分位数，避免背景噪声和异常值影响。
- `deproject_to_3d(...)`
  - 使用相机内参将像素坐标与深度值反投影到相机坐标系。
- `smooth_position(...)`
  - 基于一阶低通滤波平滑位置。
- `update_object_cache(...)`
  - 更新缓存中的物体位置和更新时间戳。
- `prune_timeout(...)`
  - 删除超过超时阈值的旧物体缓存。

## 运行说明

节点入口：

```bash
ros2 run object_pose_pkg object_pose_node
```

可以通过 ROS 参数覆写默认值：

```bash
ros2 run object_pose_pkg object_pose_node \
  --ros-args -p base_frame:=base_link -p position_smoothing_alpha:=0.2
```

## 注意事项

- `TrackingResult` 中必须包含 `bbox` 和 `object_name`。
- 深度图编码应为 `16UC1` 或 `32FC1`，否则深度计算可能不正确。
- 相机内参依赖 `/camera/depth/camera_info`，在启动后应尽快收到该消息。
- TF 树中需存在相机坐标系到 `base_frame` 的变换；否则无法将点转换到基座坐标系。
- 节点中已发布静态 TF：`mic_link -> camera_link`，用于固定相机外参。

## 依赖

- `rclpy`
- `sensor_msgs`
- `geometry_msgs`
- `std_msgs`
- `tf2_ros`
- `tf2_geometry_msgs`
- `cv_bridge`
- `message_filters`
- `magpie_interfaces`

## 未来扩展方向

- 补全 `/object_debug` 图像发布逻辑，便于可视化深度与 bbox 匹配结果。
- 增加对多目标跟踪结果的更细粒度滤波策略。
- 支持可配置的相机内参与多相机输入。

