# `/preset_pose` 话题说明（简版）

## 1. 目的

`/preset_pose` 用于发布机械臂的**预设姿态指令**，让下游节点（动作执行器或姿态管理节点）根据字符串名称，执行对应的固定姿态切换。

这类姿态通常用于任务流程中的关键阶段，例如：
- 导航前收拢
- 抓取前预备
- 放置前预备
- 复位/安全位

## 2. 话题定义

- 话题名：`/preset_pose`
- 消息类型：`std_msgs/msg/String`
- 消息字段：`data`（字符串）

示例：

```bash
ros2 topic pub --once /preset_pose std_msgs/msg/String "{data: 'pre-grasp_pose'}"
```

## 3. 当前已使用值

在 `vlm_engine_pkg/vlm_engine_pkg/magpie_inference.py` 中，当前发布的值为：

- `pre-grasp_pose`

语义：抓取预备位姿（机器人进入抓取前的准备姿态）。

## 4. 推荐姿态命名（建议统一）

建议统一使用小写英文 + 连字符或下划线（全项目保持一种风格即可）。  
下面给出推荐词表（可按项目实际关节配置扩展）：

- `navigation_pose`：导航姿态（移动/巡航时的安全姿态）
- `pre-grasp_pose`：抓取预备姿态
- `grasp_pose`：抓取执行姿态
- `pre-place_pose`：放置预备姿态
- `place_pose`：放置执行姿态
- `home_pose`：归位姿态
- `safe_pose`：安全姿态（避障/停机过渡）

## 5. 使用建议

- 发布端只负责发送姿态名称，不耦合具体关节角。
- 执行端维护“姿态名 -> 关节目标”的映射表，便于统一调整。
- 对未知姿态名要有兜底处理（日志告警 + 拒绝执行）。
- 建议后续补充一个订阅节点文档，明确每个姿态的关节角与执行速度限制。

