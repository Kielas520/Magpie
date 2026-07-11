# Magpie — AI Agent Reference

ROS 2 Humble VLM-driven robotic manipulation with UR5 + Robotiq 2F-140.

## Project Location

`~/magpie`

## Source Packages (src/)

```
src/
├── magpie_interfaces/        # .msg / .srv definitions
├── vlm_engine_pkg/           # VLM inference: magpie_inference.py
├── tracking_pkg/             # [Legacy/v2] OSTrack visual tracking
├── object_pose_pkg/          # [Legacy/v2] 2D→3D pose projection
├── kalman_predictor/         # Kalman6D (15-state) dual-source EKF
├── foundationpose_pkg/       # [v3] FoundationPose 6-DoF coordinator + Cutie
├── global_planner_pkg/       # Topic-driven state machine (GOHOME→IDLE→MOVING→GRIPPING→RELEASING)
├── ur_rtde_control_pkg/      # UR5 RTDE control (servoL/moveL/servoJ, 500Hz)
├── gripper_pkg/              # Robotiq 2F-140 Modbus RTU
├── magpie_bringup/           # Launch files & config
└── k4a_ros2_bridge/        # Azure Kinect ROS 2 bridge (C++)
```

## Architecture Versions

| Version | Perception | Tracking | Pose Estimation | Fusion | Status |
|---------|-----------|----------|----------------|--------|--------|
| v1 (archived) | VLM → VLM | CSRT per-frame Action | Depth projection | — | Legacy |
| v2 (fallback) | VLM → OSTrack | OSTrack-256 batch | Depth backproject | Kalman3D (6D CV) | Available |
| v3 (current) | VLM → Coordinator | Cutie (mask) + FP (6D) | FoundationPose 6D | Kalman6D (15D dual-source) | Primary |

### v3 key changes (FoundationPose 6D):
- **Coordinator node** replaces tracking_pkg + object_pose_pkg: `foundation_pose_coordinator.py`
- **First-frame pipeline**: VLM bbox → SAM-HQ segmentation → Hunyuan3D mesh → FP register → Cutie init
- **Tracking loop**: Cutie 30Hz 2D mask + FP 5Hz async 6D → dual-source Kalman fusion
- **Kalman 15D EKF**: state = [pos, vel, rpy, rpy_vel, offset_xyz] with dual measurement sources
- **6-DoF grasping**: dynamic approach axis from object orientation, grasp feasibility check, gravity snap
- **Services**: `/foundation_pose/init` triggers full init pipeline

### v2 key differences from v1:
- `global_planner` → `/arm_cmd` (Topic, ArmCmd) → `ur_rtde_controller_node` (servoL/moveL/servoJ)
- No ROS Action, pure Topic-driven state machine
- State machine: GOHOME → IDLE → MOVING → GRIPPING → RELEASING
- VLM fire-and-forget via `/executor/task_json`, new task preempts current
- Alignment axis decomposition replaces Z-axis hard clamps

## Key Files

| File | Role |
|------|------|
| `src/vlm_engine_pkg/vlm_engine_pkg/magpie_inference.py` | VLM node: LLM chat → JSON task graph + FP init trigger |
| `src/vlm_engine_pkg/vlm_engine_pkg/vlm_core/prompt.py` | System prompts (MAGPIE_PROMPT + IMG_TO_BBOX) |
| `src/vlm_engine_pkg/vlm_engine_pkg/vlm_core/config.py` | 14 LLM backends (DashScope, vLLM, Zhipu) |
| `src/foundationpose_pkg/foundationpose_pkg/foundation_pose_coordinator.py` | [v3] FP coordinator: SAM-HQ→Hunyuan3D→FP→Cutie pipeline |
| `src/foundationpose_pkg/foundationpose_pkg/cutie_engine.py` | [v3] Cutie VOS model wrapper for 2D mask tracking |
| `src/foundationpose_pkg/foundationpose_pkg/fp_client.py` | [v3] FP ZMQ REQ/REP client |
| `src/foundationpose_pkg/foundationpose_pkg/samhq_client.py` | [v3] SAM-HQ HTTP /segment client |
| `src/foundationpose_pkg/foundationpose_pkg/hunyuan3d_client.py` | [v3] Hunyuan3D async mesh generation |
| `src/foundationpose_pkg/foundationpose_pkg/glb_utils.py` | [v3] GLB mesh cache, hash dedup, scaling |
| `src/tracking_pkg/tracking_pkg/local_tracking_node.py` | [v2] OSTrack multi-object tracker (batch mode) |
| `src/object_pose_pkg/object_pose_pkg/object_pose_node.py` | [v2] Bbox+depth → 3D pose (batch mode) |
| `src/kalman_predictor/kalman_predictor/kalman_predictor_node.py` | [v3] 15-state EKF dual-source fusion (FP 6D + Cutie 3D) |
| `src/kalman_predictor/kalman_predictor/kalman6D.py` | 15D EKF with numba JIT |
| `src/global_planner_pkg/global_planner_pkg/global_planner_node.py` | State machine + Topic control + 6D grasp |
| `src/global_planner_pkg/global_planner_pkg/axis_align.py` | Approach axis + grasp feasibility computation |
| `src/global_planner_pkg/global_planner_pkg/constraint.py` | ConvexHull workspace + ray-intersection clamping |
| `src/ur_rtde_control_pkg/ur_rtde_control_pkg/ur_rtde_controller_node.py` | UR5 RTDE (servoL/moveL/servoJ) |
| `src/ur_rtde_control_pkg/ur_rtde_control_pkg/rtde_session.py` | RTDE session with 3 IK solvers |
| `src/ur_rtde_control_pkg/ur_rtde_control_pkg/ruckig_interpolator.py` | Cartesian + Joint Ruckig OTG |
| `src/gripper_pkg/gripper_pkg/robotiq_2f140_node.py` | Gripper ROS node |
| `src/gripper_pkg/gripper_pkg/robotiq_2f140_agent.py` | Gripper Modbus agent |
| `src/magpie_bringup/launch/full_pipeline_ur5.launch.py` | Full pipeline launch (v2 fallback) |
| `src/foundationpose_pkg/launch/foundation_pose.launch.py` | v3 FoundationPose launch |

## Data Flow

### V3 (FoundationPose 6D, current)
```
Camera (Azure Kinect) → VLM detection → SAM-HQ segment → Hunyuan3D mesh
    → FoundationPose register (6D) → Cutie init (2D mask) → Tracking loop:
        Cutie 30Hz mask + FP 5Hz async 6D → Kalman6D 15-state dual-source fusion
        → GlobalPlanner (6D dynamic-axis grasp) → UR5 RTDE / Gripper
```

### V2 (OSTrack + depth projection, fallback)
```
Camera (Azure Kinect) → OSTrack tracking → 3D pose (depth backproject, batch-mode)
    → Kalman 6D prediction → GlobalPlanner (沿轴分解) → UR5 RTDE / Gripper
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

### V3 (FoundationPose 6D)
```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch foundationpose_pkg foundation_pose.launch.py \
  fp_address:=tcp://192.168.10.242:5555 \
  samhq_url:=http://192.168.10.242:9003 \
  hunyuan3d_url:=http://192.168.10.242:18081 \
  camera_frame:=rgb_camera_link
```

### V2 (legacy fallback)
```bash
ros2 launch magpie_bringup full_pipeline_ur5.launch.py \
  robot_ip:=192.168.10.174 speed:=0.25 acceleration:=0.5 gripper_port:=/dev/ttyUSB0
```

## Known Issues

- FoundationPose: ZMQ REQ/REP client (`fp_client.py`) protocol may need updates for newer server versions
- Two deprecated ZMQ clients exist: `foundation_pose_bridge.py` (PUSH/SUB, marked deprecated) and `remote_foundation_pose_client.py` (old REQ/REP)
- Cutie VOS model requires significant VRAM (~10GB+); use `cutie_max_internal_size:=480` for GPUs with <24GB
- Hunyuan3D mesh generation takes ~2min on first call; subsequent runs use cache

## Links

- [README.md](../../README.md) — navigation hub & quick start
- [Startup Guide](../startup/bringup.md) — FoundationPose 6D 启动指南
- [E2E Checklist](../startup/e2e_checklist.md) — 端到端验证清单
- [FoundationPose Pipeline](foundationpose_pipeline.md) — v3 管线详解
- [Data Pipeline](data_pipeline.md) — v2/v3 数据流详解
- [Environment](../setup/environment.md) — conda & deps
