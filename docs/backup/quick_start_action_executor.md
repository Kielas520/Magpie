# Action Executor 快速开始指南

## 🎯 目标

实现VLM JSON任务序列到机械臂执行的中间层，连接感知和执行。

## 📋 实现路径（3个阶段）

### 阶段0：MVP（最小可行产品）- **从这里开始！**

**目标**：验证核心流程能跑通

**步骤**：
1. ✅ 创建ROS 2包：`action_executor_pkg`
2. ✅ 实现 `ObjectPoseManager`（位姿缓存管理器）
3. ✅ 实现 `ActionExecutorNode`（基础节点，只支持moveTo）
4. ✅ 测试：从VLM JSON到机械臂移动

**预计时间**：2-3小时

**验证标准**：
- 能够接收VLM JSON
- 能够查询物体位姿
- 能够调用机械臂Action并成功移动

---

### 阶段1：核心功能

**目标**：实现常用的动作执行器

**步骤**：
1. 创建执行器基类 `BaseExecutor`
2. 实现 `MoveToExecutor`（重构MVP中的代码）
3. 实现 `GripExecutor`（夹爪控制）
4. 实现 `ReleaseExecutor`（释放物体）
5. 实现执行器注册表机制

**预计时间**：1-2天

---

### 阶段2：完善和优化

**目标**：错误处理、状态管理、动态追踪

**步骤**：
1. 添加错误处理和重试机制
2. 实现任务状态管理（TaskContext）
3. 实现动态追踪（MoveToExecutor增强版）
4. 添加日志和监控

**预计时间**：2-3天

---

## 🚀 立即开始（阶段0）

### 步骤1：创建包

```bash
cd /home/oscar/magpie_ws_test
./scripts/create_action_executor_pkg.sh
```

或者手动创建：
```bash
cd src
ros2 pkg create --build-type ament_python action_executor_pkg
```

### 步骤2：参考实现指南

详细代码请参考：**`docs/action_executor_implementation_guide.md`**

该文档包含：
- ✅ 完整的代码框架
- ✅ ObjectPoseManager实现
- ✅ ActionExecutorNode MVP实现
- ✅ package.xml和setup.py配置
- ✅ 测试方法

### 步骤3：按顺序实现

1. **先实现ObjectPoseManager**（最简单，约50行代码）
   - 订阅 `/object_pose/target`
   - 维护位姿缓存
   - 提供查询接口

2. **再实现ActionExecutorNode基础版**（约100行代码）
   - 接收VLM JSON
   - 解析任务序列
   - 调用ObjectPoseManager查询位姿
   - 调用ExecutePose Action

3. **测试验证**
   - 确保所有依赖节点在运行
   - 发送测试服务请求
   - 观察机械臂是否移动

---

## 🔍 关键理解点

### 1. 数据流

```
VLM JSON (acts: [["moveTo", "red_cup"]])
    ↓
ActionExecutorNode 解析
    ↓
ObjectPoseManager 查询位姿
    ↓
调整位姿（物体上方10cm）
    ↓
调用 /execute_pose Action
    ↓
机械臂移动
```

### 2. 核心组件关系

```
ActionExecutorNode (主节点)
    ├── ObjectPoseManager (位姿管理)
    ├── ActionClient (机械臂控制)
    └── Executors (动作执行器)
```

### 3. 为什么从MVP开始？

- **降低复杂度**：先跑通流程，再逐步完善
- **快速验证**：确保方向正确
- **迭代开发**：每完成一个阶段都能看到效果

---

## 📚 参考资源

1. **设计文档**：`docs/action_executor_design.md`（架构设计）
2. **实现指南**：`docs/action_executor_implementation_guide.md`（详细代码）
3. **现有代码参考**：
   - `src/vlm_engine_pkg/` - VLM节点实现
   - `src/object_pose_pkg/` - 位姿节点实现
   - `src/ruckig_pkg/` - Action服务器实现

---

## ❓ 遇到问题？

### 问题1：不知道如何调用Action客户端

**参考**：`docs/action_executor_implementation_guide.md` 中的 `_call_execute_pose_action` 方法

### 问题2：位姿查询失败

**检查**：
- `/object_pose/target` topic是否有数据
- 物体名称是否匹配
- 位姿是否过期（检查时间戳）

### 问题3：机械臂不移动

**检查**：
- `/execute_pose` Action服务器是否运行
- 目标位姿是否在工作空间内
- Action返回的错误信息

---

## 💡 开发建议

1. **先跑通，再优化**：MVP阶段不要追求完美，先让流程跑通
2. **单步调试**：每个组件单独测试
3. **日志完善**：添加足够的日志输出，便于调试
4. **小步迭代**：完成一个功能就测试一个

---

## ✅ 完成标准

**阶段0完成标志**：
- [ ] 能够接收VLM JSON服务请求
- [ ] 能够查询到物体位姿
- [ ] 能够成功调用机械臂Action
- [ ] 机械臂能够移动到目标位置

**达到以上标准后，就可以进入阶段1了！**

---

*祝开发顺利！如有问题，参考详细实现指南文档。*
