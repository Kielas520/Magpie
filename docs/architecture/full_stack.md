# Magpie — AI Agent Reference

ROS 2 Humble VLM-driven robotic manipulation with UR5 + Robotiq 2F-140.

## Project Location

`/home/tsingtech/synapath_ros_multimodal/synapath_ros_multimodal_control`

## Source Packages (src/)

```
src/
├── magpie_interfaces/        # .action / .msg / .srv definitions
├── vlm_engine_pkg/           # VLM inference: magpie_inference.py
├── tracking_pkg/             # OSTrack visual tracking: local_tracking_node.py
├── object_pose_pkg/          # 2D→3D pose: object_pose_node.py
├── kalman_predictor/         # Kalman6D pose prediction
├── foundationpose_pkg/       # 6-DoF FP client (ZMQ, dev phase)
├── global_planner_pkg/       # Topic-driven decision layer (replaces action_executor_pkg)
├── action_executor_pkg/      # [Legacy] VLM JSON → Action-based arm/gripper (archived)
├── ur_rtde_control_pkg/      # UR5 RTDE Cartesian control (servoL/moveL, 500Hz)
├── gripper_pkg/              # Robotiq 2F-140 Modbus RTU
├── magpie_bringup/           # Launch files & config
└── voice_command_pkg/        # ASR → VLM bridge (stub)
```

## Architecture Versions

| Version | Decision Layer | Communication | Tracking | Status |
|---------|---------------|---------------|----------|--------|
| v1 (archived) | `action_executor_pkg` | ROS Action (nested) | Per-frame Action goal | Legacy |
| v2 (current) | `global_planner_pkg` | Topic (fire-and-forget) | 50Hz servoL stream | Current |

v2 key changes:
- `global_planner` → `/arm_cmd` (Topic, ArmCmd) → `ur_rtde_controller_node` (servoL/moveL/servoJ)
- No ROS Action, pure Topic-driven state machine
- State machine: GOHOME → IDLE → MOVING → GRIPPING → RELEASING
- VLM fire-and-forget via `/executor/task_json`, new task preempts current
- Alignment axis decomposition replaces Z-axis hard clamps and constraint circles
- `/object_pose/stop` and `/kalman/stop` services for session cleanup

## Key Files

| File | Role |
|------|------|
| `src/vlm_engine_pkg/vlm_engine_pkg/magpie_inference.py` | VLM node: LLM chat → JSON task graph |
| `src/vlm_engine_pkg/vlm_engine_pkg/vlm_core/prompt.py` | MAGPIE_PROMPT system prompt |
| `src/vlm_engine_pkg/vlm_engine_pkg/vlm_core/config.py` | LLM backends (DashScope, vLLM, GLM) |
| `src/tracking_pkg/tracking_pkg/local_tracking_node.py` | OSTrack multi-object tracker (batch mode) |
| `src/object_pose_pkg/object_pose_pkg/object_pose_node.py` | Bbox+depth → 3D pose |
| `src/kalman_predictor/kalman_predictor/kalman_predictor_node.py` | EKF prediction |
| `src/global_planner_pkg/global_planner_pkg/global_planner_node.py` | V2 state machine + Topic control |
| `src/action_executor_pkg/action_executor_pkg/action_executor_node.py` | [Archived] Task execution |
| `src/action_executor_pkg/action_executor_pkg/executors/atomic_actions.py` | [Archived] moveTo/grip/release |
| `src/ur_rtde_control_pkg/ur_rtde_control_pkg/ur_rtde_controller_node.py` | UR5 RTDE driver (servoL/moveL/servoJ) |
| `src/gripper_pkg/gripper_pkg/robotiq_2f140_agent.py` | Gripper Modbus agent |
| `src/gripper_pkg/gripper_pkg/robotiq_2f140_node.py` | Gripper ROS node |
| `src/magpie_bringup/launch/full_pipeline_ur5.launch.py` | 全流程 launch (Topic 驱动) |
| `src/magpie_bringup/launch/tracking_test_ur5.launch.py` | 连续跟踪调试 launch |

## Data Flow (V2)

```
Camera (Azure Kinect) → OSTrack tracking → 3D pose (depth backproject, batch-mode)
    → Kalman 6D prediction → GlobalPlanner (沿轴分解, Topic-driven state machine)
    → ur_rtde_control (servoL/moveL/servoJ via TCP:30004) / gripper_pkg (Modbus RTU)
```

## VLM JSON Protocol

```json
{
  "say": "<natural language response>",
  "task": "<task description>",
  "acts": [["moveTo", "obj_name"], ["grip", "obj_name"], ["release"]],
  "objs": {"obj_name": [x1, y1, x2, y2]}
}
```
- `objs` coordinates: normalized 0-1000

## Launch

```bash
source /opt/ros/humble/setup.bash
source ~/Azure_Kinect_ROS_Driver/install/setup.bash
source install/setup.bash
ros2 launch magpie_bringup full_pipeline_ur5.launch.py \
  robot_ip:=192.168.10.174 speed:=0.25 acceleration:=0.5 gripper_port:=/dev/ttyUSB0
```

Parameters: `speed` (default 0.25), `acceleration` (default 0.5), `gripper_port` (default /dev/ttyUSB0).

## Known WIP / Stubs

- `voice_command_pkg`: ASR raises `NotImplementedError`, need Whisper or similar
- `foundationpose_pkg`: ZMQ client design phase, intended to replace object_pose_pkg

## Branch

`feature/q5-dual-arm` (currently on a UR5 + Robotiq sub-branch)

## Links

- [README.md](../README.md) — navigation hub & quick start
- [Startup Guide](startup/bringup.md) — Topic-driven 启动指南
- [UR5 Guide](startup/using_the_ur5.md) — UR5 RTDE setup
- [Data Pipeline](architecture/data_pipeline.md) — detailed data flow
- [Environment](setup/environment.md) — conda & deps
