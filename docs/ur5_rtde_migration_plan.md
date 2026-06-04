# UR5 控制链路迁移方案：ros2_control → RTDE

## 一、背景与动机

| 维度 | 旧方案（ros2_control） | 新方案（RTDE） |
|------|----------------------|--------------|
| IK 计算 | 主机端数值 IK (damped LS, ~10ms) | UR5 控制器内置解析解 (~1ms) |
| 轨迹规划 | 单点 JointTrajectory, 无 velocity profile | `moveL` 自带梯形速度/加速度 profile |
| 通信延迟 | >100ms (Action 协议 + ros2_control 层) | <10ms (RTDE TCP:30004, 500Hz) |
| 取消延迟 | 需等待 Action 完成 | `stopL` 即时停止 |
| 速度缩放 | 依赖 `scaled_joint_trajectory_controller` | UR5 示教器 slider 原生支持 |
| 上游改动 | — | **零改动**（`/execute_pose` Action 接口不变） |

## 二、当前链路（ros2_control）

```
┌─────────────────────────────────────────────────────────────────┐
│  ROS 2 侧                                                       │
│                                                                  │
│  VLM → Tracking → Object Pose → Kalman → Action Executor        │
│                                                  │               │
│                                    /execute_pose Action          │
│                                                  │               │
│                              ur5_ik_adapter_node                 │
│                               (数值 IK, ~10ms)                   │
│                                                  │               │
│                    /scaled_joint_trajectory_controller/          │
│                       follow_joint_trajectory (Action)           │
│                                                  │               │
│                              ros2_control                        │
│                        controller_manager                        │
│                        hardware_interface                        │
│                                                  │               │
├──────────────────────────────────────────────────┼───────────────┤
│                                          TCP:50002               │
│                                    ExternalControl URCap         │
│                                            UR5                   │
└─────────────────────────────────────────────────────────────────┘
```

### 涉及的关键文件

| 文件 | 作用 |
|------|------|
| `src/bringup/launch/full_pipeline_ur5.launch.py` | 全管线启动，加载 UR 驱动 + IK 适配器 |
| `src/bringup/launch/ur5_keyboard_control.launch.py` | 键盘控制启动 |
| `src/ruckig_pkg/ruckig_pkg/ur5_ik_adapter_node.py` | Cartesian PoseStamped → 数值 IK → FollowJointTrajectory Action |
| `src/keyboard_control_pkg/keyboard_control_pkg/keyboard_control_node.py` | 键盘步进控制，急停发 FollowJointTrajectory |
| `scripts/ur_launch.sh` | 旧 MoveIt Servo 路径启动脚本（已基本废弃） |
| `src/magpie_interfaces/action/ExecutePose.action` | 共享 Action 接口（迁移后不变） |

## 三、目标链路（RTDE）

```
┌─────────────────────────────────────────────────────────────────┐
│  ROS 2 侧                                                       │
│                                                                  │
│  VLM → Tracking → Object Pose → Kalman → Action Executor        │
│                                                  │               │
│                                    /execute_pose Action          │
│                                 （接口不变，零改动）               │
│                                                  │               │
│                          ur_rtde_controller_node                 │
│                           ├─ moveL / stopL (RTDE 写入)           │
│                           ├─ /ur_rtde_controller/joint_states    │
│                           └─ /ur_rtde_controller/tcp_pose        │
│                                                  │               │
│  ur_robot_driver (headless) ──── TF + /joint_states (冗余)       │
│       │                                                          │
│       └─→ robot_state_publisher → TF: base_link → tool0         │
│                                                                  │
├──────────────────────────────────────────────────┼───────────────┤
│  RTDE (绕开 ros2_control)                         │               │
│                                          TCP:30004               │
│                                        RTDE 500Hz                │
│                                            │                     │
│                                      UR5 控制器                   │
│                                      - 内置 IK (解析解)          │
│                                      - 轨迹规划 (梯形 profile)    │
│                                      - 关节伺服 (500Hz)          │
│                                                                  │
│  ExternalControl URCap 仍在 UR5 运行 (port 50002),               │
│  但不接收控制指令，仅维持连接状态。                               │
└─────────────────────────────────────────────────────────────────┘
```

### Action 交互流程

```
Client (action_executor / keyboard_control_node)
  │
  ├─ Send Goal (PoseStamped in base_link)
  │     │
  │     ▼
  │  ur_rtde_controller_node:
  │    ├─ 四元数 → 轴角 转换
  │    ├─ RTDEControlInterface.moveL(target, speed, accel, async=True)
  │    ├─ 循环 (每 ~50ms):
  │    │   ├─ 检查取消请求 → stopL() + cancel
  │    │   ├─ 检查 isSteady() (连续 5 次 True → 到位)
  │    │   ├─ 发布 Feedback (current_pose, progress, time_remaining)
  │    │   └─ 超时 → stopL() + abort
  │    └─ 到位 → succeed
  │
  ├─ Feedback (current_pose, progress, time_remaining)
  │
  └─ Result (success + error_message)
```

## 四、需要变更的文件

### 4.1 新建：`src/ur_rtde_control_pkg/` 源码

当前状态：目录存在，但只有 `.pyc` 编译缓存，缺少以下源码文件。

| 文件 | 说明 |
|------|------|
| `package.xml` | ROS 2 包声明，依赖 `rclpy`, `magpie_interfaces`, `sensor_msgs`, `geometry_msgs`, `std_msgs`, `tf2_ros` |
| `setup.py` | 注册 `ur_rtde_controller_node` entry point |
| `setup.cfg` | Python 包配置（`scripts_dir` 指向 `scripts`，`install_dir` 指向 `lib/ur_rtde_control_pkg`） |
| `ur_rtde_control_pkg/__init__.py` | 空文件 |
| `ur_rtde_control_pkg/ur_rtde_controller_node.py` | 核心控制器（详见 §4.1.1） |

#### 4.1.1 `ur_rtde_controller_node.py` 设计要点

**Action Server: `/execute_pose`**，接口与当前 `ur5_ik_adapter_node` 完全一致：

- **Goal**: `geometry_msgs/PoseStamped target_pose`
- **Result**: `bool success`, `string error_message`
- **Feedback**: `PoseStamped current_pose`, `float64 progress`, `float64 time_remaining`

**参数**：

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `robot_ip` | `192.168.10.174` | UR5 控制柜 IP |
| `speed` | `0.25` | moveL 线速度 (m/s)，范围 0.01–1.0 |
| `acceleration` | `1.2` | moveL 加速度 (m/s²)，范围 0.1–5.0 |
| `timeout_sec` | `30.0` | 单次 moveTo 超时 (s) |
| `frame_id` | `base_link` | 目标位姿参考坐标系 |
| `reconnect_attempts` | `5` | RTDE 断连最大重试次数 |
| `reconnect_delay_sec` | `3.0` | 重试间隔 (s) |

**核心逻辑伪码**：

```python
class URRTDEControllerNode(Node):
    def __init__(self):
        # 参数声明
        # Action Server: /execute_pose
        # RTDE 连接: RTDEControlInterface + RTDEReceiveInterface
        # Timer: 20Hz 发布 /ur_rtde_controller/joint_states, /ur_rtde_controller/tcp_pose
        # Auto-reconnect 逻辑

    def _execute_cb(self, goal_handle):
        target = goal_handle.request.target_pose
        
        # 1. Quaternion → Axis-Angle
        aa_vec = quat_to_axis_angle(target.pose.orientation)
        target_vec = [target.pose.position.x, target.pose.position.y,
                      target.pose.position.z,
                      aa_vec.rx, aa_vec.ry, aa_vec.rz]
        
        # 2. 发送 moveL (异步)
        self._ctrl.moveL(target_vec, self._speed, self._accel, async=True)
        
        # 3. 循环等待到位/取消/超时
        steady_count = 0
        deadline = time.monotonic() + self._timeout
        
        while time.monotonic() < deadline:
            if goal_handle.is_cancel_requested:
                self._ctrl.stopL(self._accel)
                goal_handle.canceled()
                return ExecutePose.Result(success=False, error_message="Cancelled")
            
            # 检查连接状态，断连则重试
            if not self._ctrl.isConnected():
                self._reconnect()
                if not self._ctrl.isConnected():
                    goal_handle.abort()
                    return ExecutePose.Result(
                        success=False,
                        error_message="RTDE connection lost during motion"
                    )
            
            if self._ctrl.isSteady():
                steady_count += 1
                if steady_count >= 5:
                    goal_handle.succeed()
                    return ExecutePose.Result(success=True)
            else:
                steady_count = 0
            
            # 发布 Feedback
            fb = ExecutePose.Feedback()
            fb.current_pose = self._get_actual_tcp_pose()
            fb.time_remaining = max(0.0, deadline - time.monotonic())
            goal_handle.publish_feedback(fb)
            
            time.sleep(0.05)  # 20Hz 轮询
        
        # 超时
        self._ctrl.stopL(self._accel)
        goal_handle.abort()
        return ExecutePose.Result(
            success=False,
            error_message=f"Timeout after {self._timeout}s"
        )
```

### 4.2 修改：`src/bringup/launch/full_pipeline_ur5.launch.py`

**变更内容**：

1. 新增 Launch 参数：
   - `rtde_speed` (默认 `0.25`)
   - `rtde_accel` (默认 `1.2`)
   - `rtde_timeout` (默认 `30.0`)

2. 替换控制器节点（第 10 节）：
   ```python
   # 旧：IK 适配器
   Node(
       package='ruckig_pkg',
       executable='ur5_ik_adapter_node',
       ...
   )
   
   # 新：RTDE 控制器
   Node(
       package='ur_rtde_control_pkg',
       executable='ur_rtde_controller_node',
       name='ur_rtde_controller_node',
       output='screen',
       parameters=[{
           'robot_ip': LaunchConfiguration('robot_ip'),
           'speed': LaunchConfiguration('rtde_speed'),
           'acceleration': LaunchConfiguration('rtde_accel'),
           'timeout_sec': LaunchConfiguration('rtde_timeout'),
       }],
   ),
   ```

3. UR 驱动保留不变（提供 TF + `/joint_states` 冗余）

### 4.3 修改：`src/bringup/launch/ur5_keyboard_control.launch.py`

**变更内容**：

1. 新增 `rtde_speed`, `rtde_accel`, `rtde_timeout` 参数
2. 将 IK 适配器节点替换为 RTDE 控制器节点（同上）

### 4.4 修改：`src/keyboard_control_pkg/keyboard_control_pkg/keyboard_control_node.py`

**变更内容**：

1. **移除** `_emergency_stop()` 中直接向 `/scaled_joint_trajectory_controller` 发 `FollowJointTrajectory` 的逻辑
2. **移除** `_stop_client`（`ActionClient` 到 `/scaled_joint_trajectory_controller`）
3. **移除** `from control_msgs.action import FollowJointTrajectory` 导入
4. **移除** `JointTrajectoryPoint` 导入
5. **简化为**：急停只需 `cancel_goal_async()`，RTDE 控制器在取消回调中自动调用 `stopL()`
6. **移除** `_js_cb` 和 `_joint_positions`（不再需要读取关节角度用于急停）

```python
# 旧版 _emergency_stop（需删除）
def _emergency_stop(self):
    if self._active_goal is not None:
        self._active_goal.cancel_goal_async()
        self._active_goal = None
        self.get_logger().warn('EMERGENCY STOP: 已取消当前运动目标')
    # 删除以下全部：direct FollowJointTrajectory send

# 新版（仅取消 Action）
def _emergency_stop(self):
    if self._active_goal is not None:
        self._active_goal.cancel_goal_async()
        self._active_goal = None
        self.get_logger().warn('EMERGENCY STOP: 已发送取消指令')
        print('\r[急停!] 机械臂将立即停止', flush=True)
```

### 4.5 不做变更的文件

| 文件 | 原因 |
|------|------|
| `src/ruckig_pkg/ruckig_pkg/ur5_ik_adapter_node.py` | 保留不动，便于回退 |
| `src/magpie_interfaces/action/ExecutePose.action` | 接口不变，无需修改 |
| `src/action_executor_pkg/` | 上游零改动 |
| `src/vlm_engine_pkg/` | 上游零改动 |
| `src/tracking_pkg/` | 上游零改动 |
| `src/object_pose_pkg/` | 上游零改动 |
| `src/kalman_predictor/` | 上游零改动 |
| `scripts/ur_launch.sh` | 旧的 MoveIt Servo 路径，已基本废弃，可后续清理 |

## 五、新增 ROS 2 接口

### Topics（由 ur_rtde_controller_node 发布）

| 名称 | 类型 | 频率 | 说明 |
|------|------|------|------|
| `/ur_rtde_controller/joint_states` | `sensor_msgs/JointState` | 20Hz | RTDE 读取的关节状态 |
| `/ur_rtde_controller/tcp_pose` | `geometry_msgs/PoseStamped` | 20Hz | RTDE 读取的 TCP 位姿 |

### Actions（服务端）

| 名称 | 类型 | 说明 |
|------|------|------|
| `/execute_pose` | `magpie_interfaces/ExecutePose` | 与旧方案接口完全一致 |

## 六、UR5 示教器配置

| 项目 | 旧方案 | 新方案 | 是否需要变更 |
|------|--------|--------|------------|
| External Control URCap | 需要 | **同样需要** | 否 |
| ExternalControl 端口 | 50002 | 50002 | 否 |
| 控制柜 IP | `192.168.10.174` | `192.168.10.174` | 否 |
| 控制协议 | ExternalControl 50002 传递轨迹 | RTDE TCP:30004 直发 moveL | **变更** |
| ros2_control | scaled_joint_trajectory_controller | **完全不用** | **变更** |

> **注意**：External Control URCap 在新方案下仍需运行以维持连接状态，但实际控制指令全部走 RTDE TCP:30004。

## 七、依赖变更

| 依赖 | 旧方案 | 新方案 | 说明 |
|------|--------|--------|------|
| `ur-rtde` | — | **需要** | `pip install ur-rtde`（已在 requirements.txt 第 40 行） |
| `ros-humble-ur-robot-driver` | 需要 | **仍需**（headless TF） | 可后续移除，改用纯 `robot_state_publisher` + RTDE joint_states |
| `ros-humble-ros2-control` | 需要 | **不再需要** | 控制链路不依赖 |
| `ros-humble-ros2-controllers` | 需要 | **不再需要** | 控制链路不依赖 |
| `ros-humble-controller-manager` | 需要 | **不再需要** | 控制链路不依赖 |

> 精简后可移除的 ROS 包（非必须）：`ros-humble-ros2-control`, `ros-humble-ros2-controllers`, `ros-humble-controller-manager`, `ros-humble-hardware-interface`, `ros-humble-joint-trajectory-controller`, `ros-humble-forward-command-controller`

## 八、实施步骤

### Step 1: 创建 RTDE 控制包源码

- [ ] 编写 `src/ur_rtde_control_pkg/package.xml`
- [ ] 编写 `src/ur_rtde_control_pkg/setup.py`
- [ ] 编写 `src/ur_rtde_control_pkg/setup.cfg`
- [ ] 编写 `src/ur_rtde_control_pkg/ur_rtde_control_pkg/__init__.py`
- [ ] 编写 `src/ur_rtde_control_pkg/ur_rtde_control_pkg/ur_rtde_controller_node.py`

### Step 2: 修改 Launch 文件

- [ ] 修改 `src/bringup/launch/ur5_keyboard_control.launch.py`（先改键盘测试用）
- [ ] 修改 `src/bringup/launch/full_pipeline_ur5.launch.py`

### Step 3: 修改键盘控制节点

- [ ] 修改 `src/keyboard_control_pkg/keyboard_control_pkg/keyboard_control_node.py` 的急停逻辑

### Step 4: 构建与安装

```bash
pip install ur-rtde
cd /home/tsingtech/synapath_ros_multimodal/synapath_ros_multimodal_control
colcon build --packages-select ur_rtde_control_pkg --symlink-install
source install/setup.bash
```

### Step 5: 键盘模式测试

```bash
# 确认 UR5 网络可达
ping -c 3 192.168.10.174

# 确认 ur-rtde 可用
python3 -c "import rtde_control; print('OK')"

# UR5 示教器：运行 External Control URCap 程序

# 启动键盘控制测试
ros2 launch bringup ur5_keyboard_control.launch.py robot_ip:=192.168.10.174

# 测试：w/s/a/d/q/e 步进，Space 急停
```

验证项：
- [ ] RTDE 连接成功（日志无 "not connected" 错误）
- [ ] 键盘步进正常响应
- [ ] Space 急停正常停止
- [ ] `/ur_rtde_controller/joint_states` 和 `/ur_rtde_controller/tcp_pose` 正常发布
- [ ] TF 树完整（`ros2 run tf2_ros tf2_echo base_link tool0`）

### Step 6: 全管线测试

```bash
ros2 launch bringup full_pipeline_ur5.launch.py robot_ip:=192.168.10.174
```

验证项：
- [ ] VLM → Tracking → Pose → Kalman → Action Executor → RTDE 全链路通
- [ ] `/execute_pose` Action 正常接收和执行
- [ ] 运动平稳（无抖动、无卡顿）
- [ ] 连续目标切换正常（取消上一个 → 发送新的）

### Step 7: 性能调优

```bash
# 调整速度/加速度
ros2 launch bringup full_pipeline_ur5.launch.py robot_ip:=192.168.10.174 \
  rtde_speed:=0.5 rtde_accel:=2.0 rtde_timeout:=60.0
```

### Step 8: 清理（可选）

确认 RTDE 方案稳定后：
- 删除 `scripts/ur_launch.sh` 或移到归档
- 移除 `requirements_ros.txt` 中不再需要的 ros2_control 相关包（可选）

## 九、回退方案

如 RTDE 方案出现问题，可立即回退到 ros2_control 路径：

```bash
# 1. 切回旧 Launch 文件（使用 git checkout 或手动恢复）
git checkout src/bringup/launch/full_pipeline_ur5.launch.py
git checkout src/bringup/launch/ur5_keyboard_control.launch.py
git checkout src/keyboard_control_pkg/keyboard_control_pkg/keyboard_control_node.py

# 2. 重新构建
colcon build --packages-select bringup keyboard_control_pkg --symlink-install

# 3. 重新启动
ros2 launch bringup full_pipeline_ur5.launch.py robot_ip:=192.168.10.174
```

`ur5_ik_adapter_node.py` 在 `ruckig_pkg` 中保持不变，无需额外恢复。

## 十、故障排查速查

| 症状 | 排查 |
|------|------|
| `RTDE not connected` | 检查网络: `ping 192.168.10.174`；确认 UR5 已开机且处于 Remote 模式 |
| `moveL failed` | 检查目标位姿是否在工作空间内（85cm 半径）；检查机器人是否处于 Protective Stop |
| 运动卡顿 | 降低速度: `rtde_speed:=0.1`；检查网络延迟: `ping -c 100 192.168.10.174` |
| Action 超时 | 增大 `rtde_timeout:=60.0`；检查目标位姿距离是否过远 |
| 导入错误 `rtde_control` | `pip install ur-rtde` |
| TF 缺失 | 确认 `ur_robot_driver` (headless) 已启动；或启动 `robot_state_publisher` |
| 键盘急停无效 | 确认 `ur_rtde_controller_node` 的 `_cancel_cb` 正确调用 `stopL()` |

## 十一、文件变更清单

| 操作 | 文件 |
|------|------|
| **新建** | `src/ur_rtde_control_pkg/package.xml` |
| **新建** | `src/ur_rtde_control_pkg/setup.py` |
| **新建** | `src/ur_rtde_control_pkg/setup.cfg` |
| **新建** | `src/ur_rtde_control_pkg/ur_rtde_control_pkg/__init__.py` |
| **新建** | `src/ur_rtde_control_pkg/ur_rtde_control_pkg/ur_rtde_controller_node.py` |
| **修改** | `src/bringup/launch/full_pipeline_ur5.launch.py` |
| **修改** | `src/bringup/launch/ur5_keyboard_control.launch.py` |
| **修改** | `src/keyboard_control_pkg/keyboard_control_pkg/keyboard_control_node.py` |
