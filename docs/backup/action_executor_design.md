# 动作执行层架构设计文档

## 目录

- [1. 概述](#1-概述)
  - [1.1 参考的开源项目](#11-参考的开源项目)
    - [1.1.1 MoveIt 任务构造器（MoveIt Task Constructor, MTC）](#111-moveit-任务构造器moveit-task-constructor-mtc)
    - [1.1.2 ROS 2 Action 通信机制](#112-ros-2-action-通信机制)
    - [1.1.3 其他设计模式参考](#113-其他设计模式参考)
    - [1.1.4 与参考项目的区别](#114-与参考项目的区别)
- [2. 系统架构](#2-系统架构)
  - [2.1 整体架构图](#21-整体架构图)
  - [2.2 数据流](#22-数据流)
- [3. 业务逻辑流程](#3-业务逻辑流程)
  - [3.1 动作执行主流程](#31-动作执行主流程)
  - [3.2 VLM 任务序列到执行器调度逻辑](#32-vlm-任务序列到执行器调度逻辑)
  - [3.3 位姿获取流程](#33-位姿获取流程)
  - [3.4 动作序列执行状态机](#34-动作序列执行状态机)
- [4. 核心组件设计](#4-核心组件设计)
  - [4.1 ActionExecutorNode](#41-actionexecutornode)
  - [4.2 动作执行器 Action Executors](#42-动作执行器-action-executors)
  - [4.3 复合任务执行器 Task Executors](#43-复合任务执行器-task-executors)
  - [4.4 物体位姿管理器 ObjectPoseManager](#44-物体位姿管理器-objectposemanager)
- [5. 关键技术细节](#5-关键技术细节)
  - [5.1 物体名称匹配](#51-物体名称匹配)
  - [5.2 位姿调整策略](#52-位姿调整策略)
  - [5.3 动作执行顺序和依赖](#53-动作执行顺序和依赖)
  - [5.4 错误处理和恢复](#54-错误处理和恢复)
  - [5.5 并发控制](#55-并发控制)
- [6. 接口定义](#6-接口定义)
  - [6.1 服务接口（可选）](#61-服务接口可选)
  - [6.2 Action接口](#62-action接口)
  - [6.3 Topic接口](#63-topic接口)
- [7. 实现计划](#7-实现计划)
  - [7.1 第一阶段：基础框架](#71-第一阶段基础框架)
  - [7.2 第二阶段：完整动作支持](#72-第二阶段完整动作支持)
  - [7.3 第三阶段：优化和增强](#73-第三阶段优化和增强)
- [8. 配置参数](#8-配置参数)
- [9. 测试策略](#9-测试策略)
  - [9.1 单元测试](#91-单元测试)
  - [9.2 集成测试](#92-集成测试)
  - [9.3 场景测试](#93-场景测试)
- [10. 注意事项](#10-注意事项)
- [11. 后续扩展](#11-后续扩展)

## 1. 概述

动作执行层（Action Executor）是连接VLM模型输出(json文本)和机械臂控制的关键组件。它负责解析VLM生成的JSON指令，根据动作类型执行相应的机械臂操作，并通过订阅物体位姿topic获取目标物体的三维坐标。

## 1.1 参考的开源项目

本架构设计借鉴了以下成熟的开源框架和设计模式：

### 1.1.1 MoveIt 任务构造器（MoveIt Task Constructor, MTC）

**相关资源**：
- [MoveIt Task Constructor 官方文档](https://ros-planning.github.io/moveit_tutorials/doc/moveit_task_constructor/moveit_task_constructor_tutorial.html)
- MoveIt 2 的 Pick and Place 教程

### 1.1.2 ROS 2 Action 通信机制

**参考点**：
- **Action Server/Client 模式**：本设计使用Action机制实现机械臂控制，符合ROS 2的最佳实践
- **三部分结构**：Goal（目标）、Feedback（反馈）、Result（结果），本设计的ExecutePose.action遵循此结构
- **长时间任务处理**：Action专门设计用于长时间运行的过程，提供定期反馈，适合机械臂移动等耗时操作
- **取消和抢占**：支持任务中途中断或覆盖，提高系统的灵活性

**相关资源**：
- [ROS 2 Actions 官方文档](https://docs.ros.org/en/humble/Concepts/About-Actions.html)
- ROS 2 Action 教程

### 1.1.3 其他设计模式参考

- **状态机模式**：参考了机器人任务执行中常用的状态机设计（但本设计采用更简单的状态管理）
- **命令模式**：每个动作执行器封装为一个独立的命令对象，便于扩展和维护
- **观察者模式**：ObjectPoseManager订阅topic并维护状态，类似于观察者模式

### 1.1.4 与参考项目的区别
1. **VLM集成**：直接解析VLM模型输出的JSON指令，这是AI驱动的机器人控制场景

3. **物体位姿管理**：专门设计了ObjectPoseManager来处理从2D检测到3D位姿的映射和查询
4. **动作语义化**：动作类型（moveTo、grip等）更贴近自然语言指令，而非底层运动规划

## 2. 系统架构

### 2.1 整体架构图

```
┌─────────────────┐
│   VLM Engine    │ 生成JSON指令
│  (vlm_robot_node)│
└────────┬────────┘
         │ JSON响应 (服务返回)
         │
         ▼
┌─────────────────┐
│ Action Executor │ 解析JSON，执行动作序列
│   (新节点)      │
└─────┬───────────┘
      │
      ├─────────────────┬──────────────────┐
      │                 │                  │
      ▼                 ▼                  ▼
┌─────────────┐  ┌──────────────┐  ┌──────────────┐
│ Object Pose │  │ Robot Arm    │  │ Gripper      │
│   Topic     │  │   Action     │  │   Control    │
│/object_pose/│  │/execute_pose  │  │  (待实现)    │
│   target    │  │              │  │              │
└─────────────┘  └──────────────┘  └──────────────┘
```

### 2.2 数据流

1. **输入**: VLM服务返回的JSON结果
   ```json
   {
     "say": "目标物体为红色杯子，位于桌面上",
     "task": "移动到红色杯子",
     "acts": [
       ["moveTo", "red_cup"]
     ],
     "objs": {
       "red_cup": [248, 497, 383, 912]
     }
   }
   ```

2. **处理流程**:
   - 解析JSON，提取动作序列 `acts`
   - 对于每个动作，判断是否需要物体坐标
   - 如果需要，从 `/object_pose/target` topic订阅并匹配物体名称
   - 调用相应的机械臂API执行动作

3. **输出**: 机械臂执行相应的物理动作

## 3. 业务逻辑流程

### 3.1 动作执行主流程

```
1. 接收VLM JSON输出
   ↓
2. 解析JSON，提取 acts 和 objs
   ↓
3. 对于 acts 中的每个动作:
   ↓
4. 判断动作类型
   ↓
   ├─ 需要物体坐标? (moveTo, grip,placeAt )
   │   ↓
   │   a. 从 objs 中获取物体名称
   │   ↓
   │   b. 从 ObjectPoseManager 查询物体3D位姿
   │   ↓
   │   c. 如果位姿不存在或过期，等待或报错
   │   ↓
   │   d. 根据动作类型调整位姿（如moveTo需要移动到物体上方）
   │   ↓
   │   e. 调用机械臂Action执行
   │   ↓
   │   f. 等待Action完成
   │
   └─ 不需要物体坐标? (release, handOver)
       ↓
       a. 直接调用相应的执行器
       ↓
       b. 执行动作（如打开夹爪）
       ↓
       c. 等待完成
   ↓
5. 所有动作执行完成，返回结果
```

### 3.2 VLM 任务序列到执行器调度逻辑

VLM 生成的 JSON 中，`acts` 字段是一串有序的“任务序列”（task sequence），例如：

```json
{
  "say": "帮你把红色杯子拿到盘子里。",
  "task": "从桌面上抓起红杯子，并放到盘子中",
  "acts": [
    ["moveTo", "red_cup"],
    ["grip", "red_cup"],
    ["moveTo", "plate"],
    ["release"]
  ],
  "objs": {
    "red_cup": [248, 497, 383, 912],
    "plate": [500, 400, 650, 550]
  }
}
```

**ActionExecutorNode 的职责**就是把这串 `acts` 映射为依次调用不同的 `ActionExecutor` 实例。核心设计包括三部分：

- **执行上下文（TaskContext）**：
  - **world_model**: 持有 `ObjectPoseManager` 等感知模块，用于根据 `object_name` 获取当前 3D 位姿
  - **motion_interface**: 封装与 ruckig/机械臂规划模块交互的接口（如“EE moveTo 某个 Pose”）
  - **gripper_interface**: 封装夹爪控制（open/close）的接口
  - **state**: 记录任务状态（当前是否抓住物体、当前目标物体名、最近一次动作结果等）

- **执行器注册表（Executor Registry）**：
  - 将 VLM 中的动作名（字符串）映射到具体的执行器类，例如：
    - `"moveTo"` → `MoveToExecutor`
    - `"grip"` → `GripExecutor`
    - `"release"` → `ReleaseExecutor`
    - `"pick"` → `PickExecutor`
    - `"place"` → `PlaceExecutor`
    - `"moveOut"` → `MoveOutExecutor`
    - `"clean"` → `CleanExecutor`
    - `"handOver"` → `HandOverExecutor`

- **顺序调度循环**：
  - 1. 从 VLM JSON 中读取 `acts`（如 `acts = result_dict["acts"]`）
  - 2. 遍历每个动作项 `act = ["moveTo", "red_cup"]`：
    - a. 解析 `action_type = act[0]`（动作名），`object_name = act[1]`（可能为空）
    - b. 在执行器注册表中查找对应的执行器类型，例如 `"moveTo"` → `MoveToExecutor`
    - c. 构造/更新 `TaskContext`：
       - 设置 `context.object_name = object_name`
       - 将 `objs` 中的 bbox 信息传给 tracking / ObjectPose 管线（可选）
    - d. 调用对应执行器的 `execute(context)` 方法：
       - 对于 `moveTo`：内部再去 `ObjectPoseManager` 查位姿，并通过 ruckig 实现动态追踪
       - 对于 `grip`：调用 `GripperInterface.close()` 并更新 `context.state`
       - 对于 `pick`/`place`：由各自的复合任务执行器拆解成多个子动作
  - 3. 所有动作执行完成后，汇总结果并反馈给上层（例如通过服务返回整体任务是否成功、错误信息等），生成`ExecuteResult`：
       - 若失败（如目标位姿获取失败、路径规划失败、超时等），重复整个 task sequence，

这个设计保证了：
- VLM 只需要关心“任务是什么”（`acts` 序列），不需要关心具体运动实现细节；
- ActionExecutorNode 统一负责**解析 VLM 任务序列 → 调用不同的原子/复合执行器**；
- 每个 Executor 只聚焦于一类动作（移动、抓取、释放、放置等），便于扩展和测试。

## TODO
### 3.3 位姿获取流程

```
1. 订阅 /object_pose/target topic
   ↓
2. 收到 ObjectPoseArray 消息
   ↓
3. 遍历 objects 列表
   ↓
4. 对于每个 ObjectPose:
   - 提取 item (物体名称)
   - 提取 pose (3D位姿)
   - 更新 ObjectPoseManager 中的缓存
   ↓
5. 当需要查询物体位姿时:
- 从缓存中查找
- 检查时间戳，判断是否过期
- 返回位姿或报错
```

### 3.4 动作序列执行状态机

```
IDLE → PARSING → EXECUTING → WAITING_POSE → MOVING → GRIPPING → ...
         ↓           ↓            ↓            ↓         ↓
      ERROR      ERROR        TIMEOUT      ERROR     ERROR
         ↓           ↓            ↓            ↓         ↓
      IDLE        IDLE         IDLE        IDLE      IDLE
```

**状态说明**:
- `IDLE`: 空闲状态，等待新任务
- `PARSING`: 解析VLM JSON输出
- `EXECUTING`: 执行动作序列
- `WAITING_POSE`: 等待物体位姿更新
- `MOVING`: 机械臂正在移动
- `GRIPPING`: 正在抓取物体
- `ERROR`: 错误状态，需要恢复

## 4. 核心组件设计

### 4.1 ActionExecutorNode

**职责**: 
- 接收VLM的JSON输出
- 解析动作序列
- 协调各个执行器执行动作
- 管理动作执行状态

**主要接口**:
- 订阅: `/object_pose/target` (ObjectPoseArray) - 获取物体3D位姿
- 客户端: `/execute_pose` (ExecutePose Action) - 控制机械臂移动
- Action: `/action_executor/execute` - 接收 VLM JSON 任务序列并执行（支持进度反馈）

### 4.2 动作执行器 (Action Executors)

#### 4.2.1 MoveToExecutor
- **功能**: 移动机械臂到目标物体位置，支持目标物体在移动过程中的动态追踪
- **输入**: 物体名称 (如 "red_cup")
- **静态版本流程（基础版）**:
  1. 从 `/object_pose/target` topic中查找匹配的物体名称
  2. 提取物体的3D位姿 (position + orientation)
  3. 根据策略调整为末端 EE 目标位姿（例如，移动到物体上方一定高度 + 固定姿态）
  4. 调用下游机械臂规划模块（如 `/execute_pose` Action 或 ruckig 轨迹节点）执行移动
  5. 等待执行完成
- **动态追踪版本流程（推荐版）**:
  1. **锁定目标物体**：根据 VLM 的 `acts` 解析出 `object_name`（如 "red_cup"），在一次任务执行过程中始终追踪这个逻辑 ID
  2. **初始规划阶段**：
     - a. 通过 `ObjectPoseManager` 获取该物体的最新 3D 位姿（包含 frame_id 和时间戳）
     - b. 将物体中心位姿转换为末端 EE 的目标位姿（如在物体正上方 `z_offset` 高度，末端朝下）
     - c. 获取当前末端 EE 位姿（例如从 `/curr_ee_pose`）
     - d. 通过下游 ruckig 规划模块，计算从当前 EE → 目标 EE 的平滑轨迹并开始执行
  3. **动态追踪阶段**（物体可能在移动）：
     - a. 周期性（如 20Hz）从 `ObjectPoseManager` 获取该物体最新 3D 位姿
     - b. 每次根据最新物体位姿重新计算“理想 EE 目标位姿”
     - c. 若新目标与上一次目标差异超过一定阈值（例如位置变化 > 2cm，且距离上次重规划已超过 100ms），则：
       - i. 读取当前末端 EE 实际位姿（作为新的轨迹起点）
       - ii. 通知 ruckig 模块取消/结束当前轨迹
       - iii. 以当前 EE 为起点、最新 EE 目标为终点，重新调用 ruckig 计算新轨迹
     - d. 如此循环，形成“边走边追”的动态跟随效果
  4. **最终靠近阶段**：
     - a. 当末端 EE 与当前目标位姿的距离小于某个“接近阈值”（例如 5cm），并且物体本身运动变缓/变化不大时，停止继续重规划
     - b. 允许当前轨迹自然执行完最后一小段，确保末端在附近稳定停下
  5. **完成与错误处理**：
     - a. 若 ruckig 报告轨迹执行完成且 EE 与目标足够接近，则返回成功
     - b. 若在某段时间内持续拿不到有效位姿（跟踪丢失）、或轨迹持续超时，则返回失败并附带错误信息

#### 4.2.2 MoveOutExecutor
- **功能**: 将物体从当前位置移出
- **输入**: 物体名称
- **流程**: 类似MoveTo，但目标位置是移除位置

#### 4.2.3 GripExecutor
- **功能**: 抓取物体
- **输入**: 物体名称
- **前置条件**:
  - 机械臂末端已由 `MoveToExecutor` 或 `PickExecutor` 移动到物体上方或附近的合适操作位姿
- **流程**:
  1. （可选）读取当前物体最新位姿，做一个很小范围的精细调整（例如向下移动 2~3cm），可继续通过 ruckig 规划一条短轨迹，保证末端正对物体
  2. 调用 `GripperInterface` 控制夹爪闭合（例如发布到 `/gripper/command` 或调用服务）
  3. （可选）通过力/位置反馈确认是否抓取成功
  4. 更新任务状态（如 `context.state.holding_object = object_name`）

#### 4.2.4 CleanExecutor
- **功能**: 清洁操作
- **输入**: 污渍位置和清洁用具
- **流程**: 需要特殊处理，可能涉及多个物体

#### 4.2.5 ReleaseExecutor
- **功能**: 释放物体（不涉及物体）
- **输入**: 无
- **流程**:
  1. 直接调用 `GripperInterface` 控制夹爪打开
  2. 更新任务状态（如 `context.state.holding_object = None`）

#### 4.2.6 HandOverExecutor
- **功能**: 将物体交给用户（不涉及物体）
- **输入**: 无
- **流程**:
  1. 使用固定配置的交接位姿（如 `hand_over_pose`，在机械臂工作空间前方、便于人手拿取的位置），通过 ruckig 规划 EE 轨迹移动到该位姿
  2. 到达后调用 `ReleaseExecutor` 打开夹爪
  3. （可选）稍微后退或上抬，离开放手位置
  
  
  

## 5. 关键技术细节

### 5.1 物体名称匹配

**问题**: VLM返回的物体名称可能与ObjectPose中的item字段不完全一致

**解决方案**:
1. **精确匹配**: 优先尝试精确匹配
2. **模糊匹配**: 如果精确匹配失败，使用字符串相似度（如Levenshtein距离）
3. **名称映射表**: 维护一个名称映射表，处理常见的不一致情况

### 5.2 位姿调整策略

**问题**: ObjectPose提供的是物体中心位置，但机械臂需要移动到合适的位置（如物体上方）

**解决方案**:
- **moveTo**: 移动到物体上方一定高度（如物体上方10cm）
- **grip**: 移动到物体中心，然后下降抓取

**位姿计算**:
```python
# moveTo 示例
target_pose = object_pose.copy()
target_pose.position.z += 0.10  # 物体上方10cm
# 可能需要调整orientation，使末端执行器垂直向下
```

### 5.3 动作执行顺序和依赖

**问题**: 某些动作有依赖关系（如grip之前必须先moveTo）

**解决方案**:
- [x] 每个执行器检查前置条件
- [x]如果前置条件不满足，自动插入必要的动作

**恢复策略**:
- 目前的策略是在整个task执行完成后，最后做一个检测，而不是在每一个aciton 内部作检测
- 位姿获取失败: 重试或报错
- 机械臂失败: 根据错误类型决定是否重试
- 超时: 取消当前动作，返回错误状态

### 5.4 并发控制

**问题**: 多个动作可能同时需要执行，需要避免冲突

**解决方案**:
- 动作序列串行执行（一个接一个）

## 6. 接口定义

### 6.1 服务接口（可选）

如果需要通过服务接收VLM JSON:

```python
# ExecuteAction.srv
string vlm_json    # VLM返回的JSON字符串
---
bool success       # 是否执行成功
string message     # 执行结果或错误信息
```

### 6.2 Action接口

使用现有的 `ExecutePose.action`:
- Goal: `geometry_msgs/PoseStamped target_pose`
- Result: `bool success, string error_message`
- Feedback: `geometry_msgs/PoseStamped current_pose, float64 progress, float64 time_remaining`

### 6.3 Topic接口

- 订阅: `/object_pose/target` (ObjectPoseArray)
- 可选发布: `/action_executor/status` (执行状态)

## 7. 实现计划

### 7.1 第一阶段：基础框架
1. 创建 `ActionExecutorNode`
2. 实现 `ObjectPoseManager`
3. 实现 `MoveToExecutor`（最基础的动作）
4. 实现动作解析和调度逻辑

### 7.2 第二阶段：完整动作支持
1. 实现 `GripExecutor` 和 `ReleaseExecutor`
2. 实现 `MoveOutExecutor`
3. 实现 `CleanExecutor` 和 `HandOverExecutor`
4. 完善错误处理

### 7.3 第三阶段：优化和增强
1. 实现位姿调整策略
2. 实现动作依赖检查
3. 实现状态机
4. 添加日志和监控

## 8. 配置参数

```python
# 节点参数
- pose_timeout: 位姿超时时间（秒）
- action_timeout: Action执行超时时间（秒）
- move_to_height_offset: moveTo时物体上方的偏移高度（米）
- pose_cache_duration: 位姿缓存有效期（秒）
- enable_fuzzy_matching: 是否启用模糊匹配
```