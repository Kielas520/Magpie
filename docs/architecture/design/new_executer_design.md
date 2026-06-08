# 第13天

Day: 2026年6月8日 01:28
type: 思考

## 重构项目决策层

新建 global_executer 包替代 action_executer

摆脱 ros2 action

#### 要求

处理整套数据管线，要求完成

```jsx
json form vlm -decode-> acts & objects -> process info -sub obj_pose & ee_pose-> executer -> ur5_rtde_control 
```

### 可能用到的方案

字典 → 存储决策动作 `0:gohome, 1: moveTo, 2: moveOut, 3: grip, 4: release`

多线程 → 数据同步，实时更新 物体位姿，末端位姿，当前决策状态等等

状态机 → 管线循环

### 解耦

1. 让vlm不再发送决策，而是发布话题消息
2. 驱动执行层只留一个控制接口，接受决策发布的位置消息，并写好gohome函数
