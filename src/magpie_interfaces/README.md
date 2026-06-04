# magpie_interfaces

Magpie 项目的公共 ROS 2 接口定义包，集中管理所有自定义 Action、Message 和 Service。

## Overview

`magpie_interfaces` 是 Magpie 系统中的通信基础层，所有其他功能包依赖此包进行 ROS 2 通信。使用 `ament_cmake` 构建，通过 `rosidl_generate_interfaces` 生成接口代码。

## Dependencies

- ROS: `geometry_msgs`, `std_msgs`, `action_msgs`, `sensor_msgs`, `vision_msgs`
- Build: `rosidl_default_generators`, `rosidl_interface_packages`

## Interfaces

### Actions

| Action | Goal | Result | Feedback |
|--------|------|--------|----------|
| `ExecutePose` | `target_pose` (PoseStamped) | `success`, `error_message` | `current_pose`, `progress`, `time_remaining` |
| `ExecuteTaskSequence` | `task_json` (string) | `success`, `actions_executed`, `error_message`, `result_json` | `current_index`, `total`, `current_action_type`, `message` |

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
from magpie_interfaces.action import ExecutePose, ExecuteTaskSequence
from magpie_interfaces.msg import TrackingResult, ObjectPose, ObjectPoseArray
from magpie_interfaces.srv import VlmCommand, StartTracking, StopTracking
```

## Key Files

```
magpie_interfaces/
├── action/ExecutePose.action
├── action/ExecuteTaskSequence.action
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
