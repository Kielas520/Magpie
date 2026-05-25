# Ruckig Trajectory Planning Workspace

## 📋 Project Overview

This is a ROS 2 workspace for smooth trajectory planning of robotic arm end-effectors based on the [Ruckig](https://github.com/pantor/ruckig) trajectory planning library. The workspace implements 6-degree-of-freedom (6DOF) Cartesian space trajectory interpolation, supporting smooth transitions for both position and orientation, and integrates with the ROS 2 Servo control framework.

### Key Features

- ✅ **6DOF Trajectory Planning**: Supports synchronized planning of end-effector position (x, y, z) and orientation (rx, ry, rz)
- ✅ **Smooth Transitions**: Seamlessly transitions from current execution state to new targets when new goals arrive
- ✅ **Real-time Response**: Supports dynamic goal updates without waiting for current trajectory completion
- ✅ **TF Integration**: Automatically retrieves current pose from TF tree with position feedback correction support
- ✅ **Servo Integration**: Seamless integration with ROS 2 Servo control framework for velocity control
- ✅ **UR Robot Support**: Provides initial pose setup node for UR robots
- ✅ **RViz Visualization**: Complete trajectory path visualization support

## 📁 Workspace Structure

```
ruckig_ws/
├── src/
│   ├── ruckig_interfaces/          # ROS 2 interface package
│   │   └── action/
│   │       └── RobotTrajectory.action  # Trajectory planning Action definition
│   └── ruckig_pkg/                  # Main functional package
│       ├── ruckig_pkg/
│       │   ├── ruckig_planner.py              # Ruckig planner core algorithm
│       │   ├── ruckig_pose_trajectory_node.py # Trajectory planning ROS 2 node
│       │   ├── ur_init_pose_node.py           # UR robot initial pose node
│       │   └── ee_tf.py                       # End-effector TF utilities
│       ├── launch/
│       │   ├── ruckig_pose_trajectory.launch.py  # Trajectory planning launch file
│       │   └── ur_init_pose.launch.py            # UR initial pose launch file
│       ├── scripts/                            # Test scripts
│       └── doc/                                 # Documentation directory
├── build/                        # Build directory
├── install/                       # Install directory
└── log/                          # Log directory
```

## 🚀 Installation and Build

### System Requirements

- **ROS 2**: Humble or higher
- **Python**: 3.8+
- **Dependencies**:
  - `ruckig` Python library
  - `numpy`
  - `scipy`

### Install Dependencies

```bash
# Install Python dependencies
pip3 install ruckig numpy scipy

# Install ROS 2 dependencies (if not already installed)
sudo apt install ros-humble-geometry-msgs \
                 ros-humble-nav-msgs \
                 ros-humble-tf2-ros \
                 ros-humble-moveit-msgs \
                 ros-humble-moveit-ros-planning-interface
```

### Build Workspace

```bash
# 1. Navigate to workspace
cd ~/ruckig_ws

# 2. Install dependencies
rosdep update
rosdep install --from-paths src --ignore-src -r -y

# 3. Build packages
colcon build --symlink-install

# 4. Source environment
source install/setup.bash
```

## 📖 Usage

### 1. Launch Trajectory Planning Node

```bash
# Launch using launch file (recommended)
ros2 launch ruckig_pkg ruckig_pose_trajectory.launch.py

# Or run node directly
ros2 run ruckig_pkg ruckig_pose_trajectory_node
```

### 2. Send Target Pose

After the node starts, it automatically retrieves the initial pose from the TF tree. You can then send target poses as follows:

```bash
# Send target pose
ros2 topic pub --once /target_ee_pose geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: 'base_link'}, \
   pose: {position: {x: 0.6, y: 0.1, z: 0.4}, \
          orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}}"
```

### 3. UR Robot Initial Pose Setup

```bash
# Use default initial pose
ros2 launch ruckig_pkg ur_init_pose.launch.py

# Custom initial pose
ros2 launch ruckig_pkg ur_init_pose.launch.py \
  target_pose.position.x:=-0.224 \
  target_pose.position.y:=0.652 \
  target_pose.position.z:=0.657
```

## 📡 ROS 2 Interfaces

### Subscribed Topics (Input)

| Topic Name | Message Type | Description |
|-----------|-------------|-------------|
| `/target_ee_pose` | `geometry_msgs/PoseStamped` | Target end-effector pose (triggers trajectory planning) |

### Published Topics (Output)

| Topic Name | Message Type | Description |
|-----------|-------------|-------------|
| `/next_ee_pose` | `geometry_msgs/PoseStamped` | Next pose point to execute (published at control cycle rate) |
| `/servo_node/delta_twist_cmds` | `geometry_msgs/TwistStamped` | Servo velocity control commands |
| `/interpolated_ee_trajectory_path` | `nav_msgs/Path` | Complete trajectory path (for RViz visualization) |

### Action Interfaces

| Action Name | Action Type | Description |
|------------|------------|-------------|
| `/robot_trajectory` | `ruckig_interfaces/RobotTrajectory` | Trajectory planning Action (goal pose, feedback, result) |

## ⚙️ Parameter Configuration

### Trajectory Planning Node Parameters

The node supports the following parameters (configurable in launch files):

| Parameter Name | Type | Default Value | Description |
|---------------|------|---------------|-------------|
| `control_cycle` | double | 0.001 | Control cycle (seconds), default 1ms (1000Hz) |
| `base_frame` | string | 'base_link' | Base frame name |
| `ee_frame` | string | 'tool0' | End-effector frame name |
| `servo_frame_id` | string | 'base_link' | Frame ID for Servo control commands |
| `max_velocity` | double[] | [5.0, 5.0, 5.0, 5.0, 5.0, 5.0] | Maximum velocity limits [vx, vy, vz, vrx, vry, vrz] |
| `max_acceleration` | double[] | [3.0, 3.0, 3.0, 3.0, 3.0, 3.0] | Maximum acceleration limits [ax, ay, az, arx, ary, arz] |
| `max_jerk` | double[] | [6.0, 6.0, 6.0, 6.0, 6.0, 6.0] | Maximum jerk limits |
| `use_axis_angle` | bool | false | Whether to use axis-angle representation (false uses Euler angles) |
| `enable_position_feedback` | bool | false | Enable position feedback (periodically read real pose from TF to correct accumulated errors) |
| `position_feedback_rate` | double | 10.0 | Position feedback frequency (Hz) |
| `velocity_scale_factor` | double | 2.8 | Velocity scale factor to amplify/reduce Ruckig output velocities |

### Parameter Configuration Example

Modify parameters in launch file:

```python
parameters=[{
    'max_velocity': [3.0, 3.0, 3.0, 3.0, 3.0, 3.0],
    'max_acceleration': [1.0, 1.0, 1.0, 1.0, 1.0, 1.0],
    'max_jerk': [0.5, 0.5, 0.5, 0.5, 0.5, 0.5],
    'control_cycle': 0.01,
    'velocity_scale_factor': 1.0,
}]
```

## 🎯 How It Works

### System Architecture

The workspace adopts a layered architecture design:

```
┌─────────────────────────────────────┐
│   ROS 2 Node (Communication Layer)   │
│   - Subscribe/Publish ROS messages   │
│   - Message format conversion         │
│   - Parameter management              │
└──────────────┬──────────────────────┘
               │ Call
               ▼
┌─────────────────────────────────────┐
│   RuckigPlanner (Algorithm Layer)   │
│   - Core algorithm logic             │
│   - ROS-independent                  │
│   - Testable and reusable            │
└─────────────────────────────────────┘
```

### Workflow

1. **Initialization**: After node startup, retrieve initial pose from TF tree and initialize Ruckig planner
2. **Goal Reception**: When `/target_ee_pose` is received:
   - Use current actual execution state (position, velocity, acceleration) as new trajectory starting point
   - Immediately start planning new trajectory
   - Achieve smooth transition without discontinuities
3. **Trajectory Generation**: Generate smooth 6DOF trajectory using Ruckig algorithm
4. **Real-time Publishing**: Publish trajectory points to `/next_ee_pose` and Servo velocity commands at control cycle rate
5. **Position Feedback** (optional): Periodically read real pose from TF to correct accumulated errors

### Smooth Transition Mechanism

- When a new goal arrives, the node immediately starts turning from current position without waiting for current trajectory completion
- Uses current execution state velocity and acceleration to ensure smooth connection
- Supports dynamic goal updates during trajectory execution

## 📊 RViz Visualization

Add the following display items in RViz:

1. **Trajectory Path**: Subscribe to `/interpolated_ee_trajectory_path` topic (type: `nav_msgs/Path`)
2. **Current Pose**: Subscribe to `/next_ee_pose` topic (type: `geometry_msgs/PoseStamped`)

## 💡 Usage Tips

### Velocity Scale Factor

The `velocity_scale_factor` parameter adjusts the magnitude of Ruckig output velocities. If the robot moves too slowly or too fast, adjust this parameter:

- Increase value: Higher motion speed
- Decrease value: Lower motion speed

### Position Feedback

Enabling `enable_position_feedback` allows periodic reading of real pose from TF during trajectory execution to correct accumulated errors. This is particularly useful for long-running operations or high-precision scenarios.

### Dynamic Goal Updates

Supports sending new goals during trajectory execution. New trajectory starts immediately, old trajectory is replaced, achieving smooth transition.

## 🐛 Troubleshooting

### Issue: Cannot Retrieve Initial Pose

**Error Message**: `Waiting for initial TF (base_link -> tool0)...`

**Solution**:
1. Ensure TF tree contains transform from `base_frame` to `ee_frame`
2. Check if coordinate frame names are correct
3. Verify TF transform using `ros2 run tf2_ros tf2_echo base_link tool0`

### Issue: Trajectory Calculation Error

**Possible Causes**:
- Target pose exceeds velocity/acceleration/jerk limits
- Distance between start and target poses is too large
- Parameter settings are unreasonable

**Solution**:
- Check and adjust `max_velocity`, `max_acceleration`, `max_jerk` parameters
- Ensure target pose is within reasonable range
- Check node logs for detailed error information

### Issue: Servo Control Not Responding

**Possible Causes**:
- Servo node not started
- Frame ID mismatch
- Velocity command frequency too low

**Solution**:
1. Ensure Servo node is running
2. Check if `servo_frame_id` parameter is correct
3. Ensure `control_cycle` is set reasonably (recommended ≤ 0.01s)

## 📝 Complete Usage Examples

### Example 1: Basic Trajectory Planning

```bash
# 1. Launch trajectory planning node
ros2 launch ruckig_pkg ruckig_pose_trajectory.launch.py

# 2. Send target pose 1
ros2 topic pub --once /target_ee_pose geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: 'base_link'}, \
   pose: {position: {x: 0.6, y: 0.1, z: 0.4}, \
          orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}}"

# 3. Send target pose 2 during trajectory execution (will immediately turn)
ros2 topic pub --once /target_ee_pose geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: 'base_link'}, \
   pose: {position: {x: 0.4, y: -0.1, z: 0.35}, \
          orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}}"
```

### Example 2: UR Robot Initialization

```bash
# 1. Launch UR robot driver and MoveIt
# (According to your specific configuration)

# 2. Set initial pose
ros2 launch ruckig_pkg ur_init_pose.launch.py

# 3. Launch trajectory planning node
ros2 launch ruckig_pkg ruckig_pose_trajectory.launch.py
```

## 📚 Related Resources

- [Ruckig Official Documentation](https://github.com/pantor/ruckig)
- [ROS 2 Documentation](https://docs.ros.org/en/humble/)
- [MoveIt 2 Documentation](https://moveit.picknik.ai/)
- [ROS 2 Servo Documentation](https://ros-planning.github.io/moveit_tutorials/doc/servo/servo_tutorial.html)

## 📄 License

Apache-2.0

## 👤 Maintainer

- oscar (happydrones123@gmail.com)

## 🤝 Contributing

Issues and Pull Requests are welcome!

