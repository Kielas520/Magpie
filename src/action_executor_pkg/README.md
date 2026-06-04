# Action Executor Package

## 概述

本包实现了VLM任务序列到机械臂执行的中间层，连接感知和执行。

## 当前进度

### ✅ 已完成

1. **ObjectPoseManager** (`object_pose_manager.py`)
   - 订阅 `/object_pose/target` topic
   - 维护物体位姿缓存
   - 提供位姿查询接口
   - 处理位姿超时

2. **ActionExecutorNode** (`action_executor_node.py`) - MVP版本
   - 接收VLM JSON任务序列
   - 解析并执行动作序列
   - 支持moveTo动作（基础版）
   - 调用ExecutePose Action控制机械臂

### 🚧 进行中

- MoveToExecutor（独立的执行器类）
- 其他动作执行器（GripExecutor、ReleaseExecutor等）

## 使用方法


### 启动 ActionExecutorNode

1. **确保依赖节点在运行**：
   ```bash
   #如果使用是实际相机的话，才启用，如果使用的是仿真环境的话，默认就实现了话题发布
   # 终端1: 启动相机
   ros2 launch orbbec_camera orbbec_camera.launch.py
   
   #启动vlm engine
   ros2 run vlm_engine_pkg vlm_engine 

   # 启动跟踪节点
   ros2 run tracking_pkg tracking_node
   
   # 终端3: 启动位姿节点
   ros2 run object_pose_pkg object_pose_node
   
    # 终端4: 启动RTDE控制器（如果还没有运行）
    # ros2 run ur_rtde_control_pkg ur_rtde_controller_node

   #终端输入指令
   ros2 service call /vlm/task_command magpie_interfaces/srv/VlmCommand \
   "{command: '请找到画面中的白色方块'}"
   ```

2. **启动ActionExecutorNode**：
   ```bash
   source install/setup.bash
   ros2 run action_executor_pkg action_executor_node
   ```

3. **测试执行任务（通过 Action）**：
   ```bash
   # 方式1: 使用测试脚本
   ros2 run action_executor_pkg test_action_executor
   
   # 方式2: 使用 ros2 action send_goal
   ros2 action send_goal /action_executor/execute magpie_interfaces/action/ExecuteTaskSequence \
     "{task_json: '{\"acts\": [[\"moveTo\", \"red_cup\"]], \"objs\": {\"red_cup\": [248, 497, 383, 912]}}'}"
   ```

### 测试 ObjectPoseManager

1. **确保依赖节点在运行**：
   ```bash
   #如果使用实际相机的话，就运行下列launch文件，
   # 终端1: 启动相机
   ros2 launch orbbec_camera orbbec_camera.launch.py
   
   #启动vlm engine
   ros2 run vlm_engine_pkg vlm_engine 

   # 终端2: 启动跟踪节点
   ros2 run tracking_pkg tracking_node
   
   # 终端3: 启动位姿节点
   ros2 run object_pose_pkg object_pose_node
   ```

2. **运行测试脚本**：
   ```bash
   # 终端4: 运行测试
   source install/setup.bash
   ros2 run action_executor_pkg test_object_pose_manager
   ```

3. **预期输出**：
   - 如果object_pose_node正在发布位姿数据，测试脚本会每秒打印一次所有物体的位姿信息
   - 如果没有任何物体，会显示 "No objects in cache. Waiting..."

### 在代码中使用 ObjectPoseManager

```python
from action_executor_pkg.object_pose_manager import ObjectPoseManager
from rclpy.node import Node

class MyNode(Node):
    def __init__(self):
        super().__init__('my_node')
        
        # 创建ObjectPoseManager
        self.pose_manager = ObjectPoseManager(self, pose_timeout_sec=2.0)
    
    def some_method(self):
        # 查询物体位姿
        pose_stamped = self.pose_manager.get_pose("red_cup")
        if pose_stamped:
            print(f"Position: {pose_stamped.pose.position}")
            print(f"Frame ID: {pose_stamped.header.frame_id}")
        else:
            print("Pose not found or expired")
```

## 下一步

参考 `docs/action_executor_implementation_guide.md` 继续实现：
- ActionExecutorNode（步骤0.3）
- MoveToExecutor（步骤1.2）
