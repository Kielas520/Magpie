# Object Pose 设计文档

`object_pose_node` 将 2D 目标跟踪结果转换为 3D 位姿信息，为机械臂操作提供精确的目标位置。

## 核心功能

- 从 2D 跟踪框中心提取深度信息
- 将 2D 像素坐标反投影为 3D 相机坐标系坐标
- 通过 TF 变换将坐标转换到机械臂基坐标系 (`base_link`)
- 持续发布目标 3D 位姿 (`/object_pose/target`)

## 数据流

```
Tracking Node (/tracking/result)
  │  TrackingResult: object_name, bbox, tracking_success
  │
  ├─ 同步(ApproximateTimeSynchronizer)
  │    /camera/depth/image_raw (深度图)
  │    /camera/depth/camera_info (相机内参)
  │
  ▼
Object Pose Node
  │ 1. 计算 bbox 底部 1/3 ROI 深度值 (可配置分位数, 默认 10%, 取物体前表面)
  │ 2. 反投影: X = (u-cx)*depth/fx, Y = (v-cy)*depth/fy, Z = depth
  │ 3. TF 变换 camera_frame → base_link
  │ 4. 一阶低通滤波 (alpha=0.3)
  │ 5. 组装 ObjectPoseArray → /object_pose/target
  │ 6. 持续发布 TF (parent=base_link, child=物体名)
  │
  ▼
Mechanical Arm / Action Executor
```

## 输入接口

| 话题 | 类型 | 说明 |
|------|------|------|
| `/tracking/result` | `TrackingResult` | 追踪结果 2D bbox (30Hz) |
| `/camera/depth/image_raw` | `sensor_msgs/Image` | 对齐深度图 (16UC1, mm) |
| `/camera/depth/camera_info` | `sensor_msgs/CameraInfo` | 相机内参 K |
| TF `camera_link` → `base_link` | TF 变换 | 相机→基座标变换 |

## 输出接口

| 话题/TF | 类型 | 说明 |
|------|------|------|
| `/object_pose/target` | `ObjectPoseArray` | 所有物体在 base_link 下的 3D 位姿 (30Hz) |
| TF | `TransformStamped` | 每个物体作为 TF child frame |

## 关键参数

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `depth_min` | 0.1 m | 有效深度下限 |
| `depth_max` | 5.0 m | 有效深度上限 |
| `position_smoothing_alpha` | 0.3 | 位置平滑系数(越小越平滑) |
| `base_frame` | `base_link` | 目标位姿参考系 |
| `camera_frame` | `camera_link` | 相机坐标系 |
| `pose_cache_timeout` | 0.5 s | 物体超时剔除 |
| `depth_roi_shrink` | 0.4 | bbox 水平 ROI 缩放比例 |
| `depth_percentile` | 10.0 | 深度分位数 (0-100, 越小越靠物体前表面) |
| `object_tf_publish_rate` | 10.0 Hz | TF 发布频率 |

## ObjectPoseManager

在 `action_executor_pkg` 中作为基础设施组件:

- 订阅 `/object_pose/target`，维护 `{物体名: PoseStamped}` 缓存
- 提供 `get_pose(name)` 同步查询和 `wait_for_pose(name, timeout)` 阻塞等待
- 支持位姿超时过期 (pose_timeout_sec)
- 所有执行器共享同一个位姿管理器，避免重复订阅和状态分散

## 算法层函数

| 函数 | 功能 |
|------|------|
| `get_depth_in_bbox()` | bbox 底部 1/3 ROI 提取深度，返回反投影点坐标 |
| `deproject_to_3d()` | 像素坐标 + 深度 → 相机系 3D 点 |
| `smooth_position()` | 一阶低通滤波 |
| `update_object_cache()` | 更新/创建物体缓存 |
| `prune_timeout()` | 删除超时的旧物体 |

## 使用

```bash
ros2 run object_pose_pkg object_pose_node
```

## 注意事项

- 深度图必须对齐到彩色图 (`depth_to_color`)
- TF 树需存在 `camera_frame → base_frame` 的变换
- 跟踪失败时 (`tracking_success == False`) 不发布新位姿
- 相机内参依赖 `/camera/depth/camera_info`，启动后应尽快收到
