# moveOut 动作歧义

## 问题

VLM prompt（`prompt.py:71`）定义了 `moveOut` 动作：

```python
availableActions = ["moveTo", "moveOut", "grip", "clean", "release", "handOver"]
```

示例中 `moveOut` 语义为"移动到目标位置但不抓取"——如 `["moveOut", "stain"]` 表示手拿毛巾移动到污渍上方。

但 planner（`global_planner_node.py:1005`）只做 skip 处理：

```python
elif action_type == 'moveOut':
    self._advance_act()   # 直接跳过，不跟踪不移动
```

## 现状

- VLM 可能返回 `moveOut`（按 prompt 中的示例）
- Planner 跳过它，效果等同于在当前位置执行下一个动作
- 如果跟在 `grip` 之后、`release` 之前，物体在抓取位置就被松开了（而不是移动到目标位置）

## 可选方案

1. **Planner 实现完整 moveOut**：像 `moveTo` 一样跟踪到目标上方，悬停后自动 `_advance_act`
2. **从 prompt 删掉 moveOut**：VLM 不会再返回，动作链路只用 `moveTo` + `release`
3. **保留现状**：`moveOut` 被 skip，用户通过修改 task 规避

## 日期

2026-07-12
