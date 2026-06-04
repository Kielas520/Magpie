# Action Executor 实现指南

## 概述

本文档提供决策层（Action Executor）的**分步实现方案**，从最简单的MVP开始，逐步扩展到完整功能。

---

## 实现策略：自底向上，逐步迭代

### 阶段划分

1. **阶段0：基础框架（MVP）** - 验证核心流程
2. **阶段1：核心执行器** - 实现最常用的动作
3. **阶段2：完善功能** - 错误处理、动态追踪等
4. **阶段3：高级功能** - 复合任务、优化等

---

## 阶段0：基础框架（MVP）- 建议从这里开始

**目标**：实现最小可运行版本，验证从VLM JSON到机械臂Action的完整流程。

### 步骤0.1：创建ROS 2包

```bash
cd /home/oscar/magpie_ws_test/src
ros2 pkg create --build-type ament_python action_executor_pkg
cd action_executor_pkg
```

### 步骤0.2：实现ObjectPoseManager（最简单，先做这个）

**文件**：`action_executor_pkg/object_pose_manager.py`

### 步骤0.3：实现基础ActionExecutorNode（最小版本）

### 步骤0.5：测试MVP

1. **构建包**：
```bash
cd /home/oscar/magpie_ws_test
colcon build --packages-select action_executor_pkg
source install/setup.bash
```

2. **启动节点**（确保VLM、tracking、object_pose节点都在运行）：
```bash
ros2 run action_executor_pkg action_executor_node
```

3. **测试**（通过服务调用）：
```bash
ros2 action send_goal /action_executor/execute magpie_interfaces/action/ExecuteTaskSequence \
  "{task_json: '{\"acts\": [[\"moveTo\", \"red_cup\"]], \"objs\": {\"red_cup\": [248, 497, 383, 912]}}'}"
```

---

## 阶段1：核心执行器

在MVP基础上，逐步添加更多执行器。

### 步骤1.1：创建执行器基类

**文件**：`action_executor_pkg/executors/base_executor.py`


### 步骤1.2：实现MoveToExecutor

**文件**：`action_executor_pkg/executors/move_to_executor.py`


### 步骤1.3：实现执行器注册表

在`ActionExecutorNode`中添加：

```python
from .executors.move_to_executor import MoveToExecutor
from .executors.base_executor import BaseExecutor, TaskContext

class ActionExecutorNode(Node):
    def __init__(self):
        # ... 之前的代码 ...
        
        # 执行器注册表
        self.executor_registry: dict[str, type[BaseExecutor]] = {
            "moveTo": MoveToExecutor,
            # 后续添加更多...
        }
        
        # 创建执行器实例
        self.executors: dict[str, BaseExecutor] = {}
        for action_type, executor_class in self.executor_registry.items():
            self.executors[action_type] = executor_class(
                self, self.pose_manager, self.action_client
            )
    
    def execute_callback(self, request, response):
        # ... 解析JSON ...
        
        context = TaskContext()
        for i, act in enumerate(acts):
            action_type = act[0]
            object_name = act[1] if len(act) > 1 else None
            
            context.object_name = object_name
            
            if action_type in self.executors:
                executor = self.executors[action_type]
                result = executor.execute(context)
                if result != ExecuteResult.SUCCESS:
                    # 处理失败...
                    pass
            else:
                self.get_logger().warn(f"Unknown action type: {action_type}")
```

---

## 阶段2：完善功能

### 2.1 添加GripExecutor和ReleaseExecutor

### 2.2 实现错误处理和重试机制

### 2.3 添加状态管理

---

## 阶段3：高级功能

### 3.1 动态追踪（MoveToExecutor增强版）

## 开发指引

1. **先跑通MVP**：确保基础流程能工作，再逐步添加功能
2. **单步调试**：每个执行器单独测试，确保逻辑正确
3. **日志完善**：添加详细的日志，便于调试
4. **错误处理**：每个步骤都要考虑失败情况
5. **测试驱动**：先写测试用例，再实现功能

---

## 常见问题

### Q1: 如何测试ObjectPoseManager？

可以手动发布ObjectPoseArray消息：
```bash
ros2 topic pub /object_pose/target magpie_interfaces/msg/ObjectPoseArray \
  "{header: {stamp: {sec: 0, nanosec: 0}, frame_id: 'camera_link'}, \
   objects: [{header: {}, item: 'red_cup', pose: {position: {x: 0.5, y: 0.3, z: 0.2}, orientation: {w: 1.0}}}]}"
```

### Q2: Action客户端调用失败怎么办？

检查：
- `/execute_pose` Action服务器是否在运行
- 目标位姿是否在机械臂工作空间内
- 坐标系是否正确

### Q3: 如何添加新的执行器？ 

1. 在`executors/`目录创建新文件
2. 继承`BaseExecutor`并实现`execute`方法
3. 在`ActionExecutorNode`的`executor_registry`中注册

---

*文档版本：v1.0*
*最后更新：2025-02-09*
