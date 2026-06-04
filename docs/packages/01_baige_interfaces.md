# magpie_interfaces — 自定义 ROS 2 接口

## 概述

`magpie_interfaces` 是Magpie项目的**公共接口定义包**，集中管理所有自定义 ROS 2 Action、Message 和 Service。其他所有功能包都依赖此包进行通信。

## 基础信息

| 项目 | 说明 |
|------|------|
| 构建类型 | `ament_cmake`（CMake 构建） |
| 接口生成 | `rosidl_generate_interfaces` |
| 外部依赖 | `geometry_msgs`, `std_msgs`, `action_msgs`, `sensor_msgs`, `vision_msgs` |
| ROS 接口包组 | `rosidl_interface_packages` |

## 接口清单

### Actions（2个）

**ExecutePose.action** — 控制机械臂末端移动到目标位姿

```
Goal:    target_pose (geometry_msgs/PoseStamped)
Result:  success (bool), error_message (string)
Feedback: current_pose (geometry_msgs/PoseStamped), progress (float64, 0~1), time_remaining (float64)
```

**ExecuteTaskSequence.action** — 执行完整的 VLM 任务序列

```
Goal:    task_json (string)        # VLM 返回的 JSON 任务描述
Result:  success (bool), actions_executed (int32), error_message (string), result_json (string)
Feedback: current_index (int32), total (int32), current_action_type (string), message (string)
```

### Messages（4个）

**InferenceResult.msg** — VLM 推理结果

```
text_output (string)      # 识别文本/回答
confidence (float32)      # 置信度
detected_object (string)  # 检测到的物体名称
```

**TrackingResult.msg** — 追踪结果

```
header (std_msgs/Header)
session_id (string)
object_name (string)
bbox (vision_msgs/BoundingBox2D)
tracking_success (bool)
```

**ObjectPose.msg** — 单个物体的 3D 位姿

```
header (std_msgs/Header)
item (string)              # 物体名，如 "red_cup"
pose (geometry_msgs/Pose)  # 3D 位置 + 朝向
```

**ObjectPoseArray.msg** — 多个物体位姿的数组

```
header (std_msgs/Header)
objects (ObjectPose[])     # 物体位姿列表
```

### Services（3个）

**VlmCommand.srv** — VLM 指令服务

```
Request:  command (string)     # 自然语言指令
Response: success (bool), result_json (string), message (string)
```

**StartTracking.srv** — 启动追踪

```
Request:  frame (sensor_msgs/Image), object_names (string[]), bboxes (float32[])
Response: success (bool), session_ids (string[]), message (string)
```
> 注意：每次调用会先关闭上一批的全部追踪器，再创建新的

**StopTracking.srv** — 停止追踪

```
Request:  session_id (string)
Response: success (bool), message (string)
```

## 在代码中使用

```python
# Action
from magpie_interfaces.action import ExecutePose, ExecuteTaskSequence

# Message
from magpie_interfaces.msg import TrackingResult, ObjectPose, ObjectPoseArray

# Service
from magpie_interfaces.srv import VlmCommand, StartTracking, StopTracking
```
