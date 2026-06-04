# Object Pose Node 设计文档

## 📋 概述

`object_pose_node` 是一个 ROS 2 节点，负责将 2D 目标跟踪结果转换为 3D 位姿信息，为机械臂操作提供精确的目标位置和姿态。

### 核心功能

- 从 2D 跟踪框中心提取深度信息
- 将 2D 像素坐标反投影为 3D 相机坐标系坐标
- 通过 TF 变换将坐标转换到机械臂基坐标系
- 持续发布目标的 3D 位姿信息

---

## 🔄 数据流架构

```
┌─────────────────┐
│  VLM Node       │  → 初始检测，输出 2D bbox
└────────┬────────┘
         │
         ▼
┌─────────────────┐
│ Tracking Node   │  → 持续跟踪，输出 2D bbox [x, y, w, h]
└────────┬────────┘
         │
         │ 订阅: /tracking/result
         │
         ▼
┌─────────────────────────────────────┐
│     Object Pose Node               │
│  ┌──────────────────────────────┐  │
│  │ 1. 计算 bbox 中心 (u, v)      │  │
│  │ 2. 读取深度值 depth(u, v)     │  │
│  │ 3. 反投影到 3D (X, Y, Z)      │  │
│  │ 4. TF 变换到 base_link        │  │
│  │ 5. 生成 Pose 消息并发布       │  │
│  └──────────────────────────────┘  │
└────────┬───────────────────────────┘
         │
         │ 发布: /object_pose/target
         │
         ▼
┌─────────────────┐
│  机械臂控制节点  │  → 接收 3D 位姿，执行抓取
└─────────────────┘
```

---

## 📥 输入接口（订阅）

### 1. 跟踪结果
- **话题**: `/tracking/result`
- **类型**: `magpie_interfaces/msg/TrackingResult`
- **频率**: ~30 Hz（与跟踪更新频率一致）
- **内容**:
  ```python
  {
    header: Header,
    session_id: string,
    object_name: string,  # 目标物体名称，如 "red_cup"
    bbox: [x, y, w, h],   # 像素坐标，左上角 + 宽高
    tracking_success: bool
  }
  ```

### 2. 对齐深度图
- **话题**: `/camera/depth_to_color/image_raw`
- **类型**: `sensor_msgs/msg/Image`
- **编码**: `16UC1` (16位无符号整数，单位：毫米)
- **说明**: 深度图已对齐到彩色图像，分辨率与彩色图一致

### 3. 相机内参
- **话题**: `/camera/depth_to_color/camera_info`
- **类型**: `sensor_msgs/msg/CameraInfo`
- **用途**: 获取相机内参矩阵 (fx, fy, cx, cy) 用于反投影

### 4. TF 变换
- **源坐标系**: `camera_link` (或 `camera_depth_optical_frame`)
- **目标坐标系**: `base_link` (机械臂基坐标系)
- **用途**: 将相机坐标系下的 3D 点转换到机械臂基坐标系

---

## 📤 输出接口（发布）

### 目标 3D 位姿
- **话题**: `/object_pose/target`
- **类型**: `magpie_interfaces/msg/ObjectPoseArray` (自定义消息，支持多目标)
- **频率**: ~30 Hz（与跟踪更新频率一致）
- **消息结构**:
  ```python
  {
    header: Header,            # 时间戳和坐标系（通常为 base_link）
    objects: [                 # 该帧中检测/跟踪到的所有目标
      {
        item: string,          # 目标物体名称，如 "red_cup"
        pose: geometry_msgs/Pose  # 3D 位姿（位置 + 四元数）
      },
      ...
    ]
  }
  ```

### 自定义消息定义

**文件 1（单个物体位姿）**: `src/magpie_interfaces/msg/ObjectPose.msg`

```msg
std_msgs/Header header
string item                    # 目标物体名称
geometry_msgs/Pose pose        # 3D 位姿
```

**文件 2（多物体位姿数组）**: `src/magpie_interfaces/msg/ObjectPoseArray.msg`

```msg
std_msgs/Header header
magpie_interfaces/ObjectPose[] objects  # 多个物体的位姿列表
```

其中 `geometry_msgs/Pose` 包含：
- `position`: `{x, y, z}` (米)
- `orientation`: `{x, y, z, w}` (四元数)

---

## 🧮 核心算法逻辑

### 步骤 1: 计算 2D 框中心

从跟踪结果中提取 bbox，计算中心点像素坐标：

```python
# 输入: bbox = [x, y, w, h] (左上角 + 宽高)
u = x + w / 2.0  # 中心点 x 坐标
v = y + h / 2.0  # 中心点 y 坐标
```

### 步骤 2: 读取深度值

从对齐深度图中读取中心点的深度值：

```python
# 深度图编码: 16UC1，单位：毫米
depth_raw = depth_image[int(v), int(u)]  # 原始深度值（毫米）
depth_m = depth_raw / 1000.0             # 转换为米
```

**异常处理**:
- 如果 `depth_m == 0` 或 `depth_m > 阈值`（如 5 米），说明深度无效
- 可以尝试在中心点周围取多个点取平均，或使用中值滤波

### 步骤 3: 反投影到 3D 相机坐标系

使用相机内参将像素坐标转换为 3D 点：

```python
# 从 CameraInfo 获取内参
fx = camera_info.K[0]  # 焦距 x
fy = camera_info.K[4]  # 焦距 y
cx = camera_info.K[2]  # 主点 x
cy = camera_info.K[5]  # 主点 y

# 反投影公式
X_camera = (u - cx) * depth_m / fx
Y_camera = (v - cy) * depth_m / fy
Z_camera = depth_m
```

### 步骤 4: TF 变换到机械臂基坐标系

使用 TF2 将相机坐标系下的点转换到 `base_link`：

```python
# 创建 3D 点（相机坐标系）
point_camera = PointStamped()
point_camera.header.frame_id = "camera_link"
point_camera.point.x = X_camera
point_camera.point.y = Y_camera
point_camera.point.z = Z_camera

# TF 变换
point_base = tf_buffer.transform(point_camera, "base_link")
X_base = point_base.point.x
Y_base = point_base.point.y
Z_base = point_base.point.z
```

### 步骤 5: 生成姿态（四元数）

**初期方案（固定姿态）**:
- 假设物体垂直放置，z 轴向上
- 使用固定的四元数，例如：`(0, 0, 0, 1)` (无旋转)

**后期方案（真实姿态）**:
- 从深度图提取物体表面法线
- 或使用点云拟合平面，计算法向量
- 将法向量转换为四元数

### 步骤 6: 组装并发布消息

```python
msg = ObjectPose()
msg.header.stamp = self.get_clock().now().to_msg()
msg.header.frame_id = "base_link"
msg.item = tracking_result.object_name
msg.pose.position.x = X_base
msg.pose.position.y = Y_base
msg.pose.position.z = Z_base
msg.pose.orientation.x = qx
msg.pose.orientation.y = qy
msg.pose.orientation.z = qz
msg.pose.orientation.w = qw

self.pose_pub.publish(msg)
```

---

## ⚙️ 实现细节

### 时间同步

由于需要同时使用跟踪结果和深度图，需要确保数据时间同步：

**方案 1: 使用 message_filters (推荐)**
```python
from message_filters import ApproximateTimeSynchronizer, Subscriber

# 创建同步器
sync = ApproximateTimeSynchronizer(
    [tracking_sub, depth_sub, camera_info_sub],
    queue_size=10,
    slop=0.1  # 允许 0.1 秒的时间差
)
sync.registerCallback(self.sync_callback)
```

**方案 2: 缓存最新数据**
- 缓存最新的深度图和相机内参
- 当收到跟踪结果时，使用缓存的深度图

### 深度值有效性检查

```python
def is_valid_depth(depth_m, min_depth=0.1, max_depth=5.0):
    """检查深度值是否有效"""
    return min_depth < depth_m < max_depth and depth_m != 0
```

### 深度值平滑处理

可以取中心点周围的小区域（如 3x3 或 5x5）的中值或均值：

```python
def get_depth_at_center(depth_image, u, v, window_size=3):
    """获取中心点周围的深度中值"""
    half = window_size // 2
    roi = depth_image[v-half:v+half+1, u-half:u+half+1]
    valid_depths = roi[roi > 0]  # 过滤无效值
    if len(valid_depths) > 0:
        return np.median(valid_depths) / 1000.0  # 转换为米
    return 0.0
```

### 跟踪失败处理

当 `tracking_success == False` 时：
- 不发布新的位姿
- 可以发布一个标记消息，或保持上一次的有效位姿

---

## 📦 依赖关系

### ROS 2 包依赖
- `rclpy`
- `sensor_msgs`
- `geometry_msgs`
- `std_msgs`
- `tf2_ros`
- `tf2_geometry_msgs`
- `cv_bridge`
- `message_filters` (可选，用于时间同步)
- `magpie_interfaces` (自定义消息)

### Python 依赖
- `numpy`
- `cv2` (OpenCV)

---

## 🔧 节点参数

```python
# 可配置参数
self.declare_parameter('depth_min', 0.1)      # 最小有效深度（米）
self.declare_parameter('depth_max', 5.0)      # 最大有效深度（米）
self.declare_parameter('depth_window_size', 3) # 深度平滑窗口大小
self.declare_parameter('base_frame', 'base_link')  # 目标坐标系
self.declare_parameter('camera_frame', 'camera_link')  # 相机坐标系
```

---

## 📊 状态机

```
┌─────────────┐
│  等待跟踪   │  ← tracking_success == False
└──────┬──────┘
       │ tracking_success == True
       ▼
┌─────────────┐
│ 读取深度值   │
└──────┬──────┘
       │ 深度有效？
       ├─ 是 → 反投影 → TF变换 → 发布位姿
       └─ 否 → 跳过本次更新
```

---

## 🚀 使用流程

1. **启动相机节点**（已有）
   ```bash
   ros2 launch orbbec_camera gemini_330_series.launch.py
   ```

2. **启动 VLM 节点**（已有）
   ```bash
   ros2 run vlm_engine_pkg vlm_engine
   ```

3. **启动跟踪节点**（已有）
   ```bash
   ros2 run tracking_pkg tracker_service_node
   ```

4. **启动 Object Pose 节点**（新增）
   ```bash
   ros2 run object_pose_pkg object_pose_node
   ```

5. **发送 VLM 指令**
   ```bash
   ros2 service call /vlm/task_command magpie_interfaces/srv/VlmCommand "{command: '找到红色杯子'}"
   ```

6. **订阅 3D 位姿**
   ```bash
   ros2 topic echo /object_pose/target
   ```

---

## 📝 后续优化方向

1. **姿态估计**:
   - 从点云提取物体表面法线
   - 使用深度学习模型估计物体姿态

2. **多目标支持**:
   - 支持同时跟踪多个物体
   - 为每个物体发布独立的位姿话题

3. **滤波和平滑**:
   - 使用卡尔曼滤波平滑 3D 位置
   - 减少抖动和噪声

4. **可视化**:
   - 在 RViz 中显示 3D 位姿
   - 显示跟踪框和深度信息

---

## 📌 注意事项

1. **坐标系一致性**: 确保 TF 树中 `camera_link` 到 `base_link` 的变换存在且正确
2. **深度图对齐**: 必须使用 `depth_to_color` 的深度图，确保与彩色图对齐
3. **时间同步**: 跟踪结果和深度图的时间戳要尽可能接近
4. **深度值单位**: 注意深度图的单位（毫米），需要转换为米
5. **异常处理**: 深度值可能为 0 或无效，需要做好异常处理
