# magpie_interfaces

Magpie 项目的公共 ROS 2 接口定义包，集中管理所有自定义 Message 和 Service。（V1 Action 已废弃删除，改用 Topic 通信）

## Overview

`magpie_interfaces` 是 Magpie 系统中的通信基础层，所有其他功能包依赖此包进行 ROS 2 通信。使用 `ament_cmake` 构建，通过 `rosidl_generate_interfaces` 生成接口代码。

## Dependencies

- ROS: `geometry_msgs`, `std_msgs`, `action_msgs`, `sensor_msgs`, `vision_msgs`
- Build: `rosidl_default_generators`, `rosidl_interface_packages`

## Interfaces

### Messages

| Message | Fields |
|---------|--------|
| `InferenceResult` | `text_output`, `confidence`, `detected_object` |
| `TrackingResult` | `header`, `session_id`, `object_name`, `bbox` (BoundingBox2D), `tracking_success` |
| `ObjectPose` | `header`, `item` (物体名), `pose` (geometry_msgs/Pose) |
| `ObjectPoseArray` | `header`, `objects` (ObjectPose[]) |

### Services

| Service | Request | Response |
|---------|---------|----------|
| `VlmCommand` | `command` (string) | `success`, `result_json`, `message` |
| `StartTracking` | `frame` (Image), `object_names` (string[]), `bboxes` (float32[]) | `success`, `session_ids`, `message` |
| `StopTracking` | `session_id` (string) | `success`, `message` |

## Usage

```python
from magpie_interfaces.msg import TrackingResult, ObjectPose, ObjectPoseArray, ArmCmd
from magpie_interfaces.srv import VlmCommand, StartTracking, StopTracking
```

## Key Files

```
magpie_interfaces/
├── msg/InferenceResult.msg
├── msg/TrackingResult.msg
├── msg/ObjectPose.msg
├── msg/ObjectPoseArray.msg
├── srv/VlmCommand.srv
├── srv/StartTracking.srv
├── srv/StopTracking.srv
├── CMakeLists.txt
└── package.xml
```
