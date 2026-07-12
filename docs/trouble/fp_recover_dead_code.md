# _do_fp_recover 死代码

## 现状

`foundation_pose_coordinator.py:331` 的 `_do_fp_recover` 方法存在但从未被调用。

## 原因

1. **re-register 太慢**：走完整 FP register 需 30-60 秒，在线跟踪期间不可行
2. **divergence 检测失效**：原来比较 "FP 位置 vs Cutie 位置" 判定偏差，现在 FP 位置被 Cutie 直接覆盖（`result[:3, 3] = cutie_pos`），两者永远相等，divergence 永不触发，re-register 永远不会被调用
3. **cutie_pos 锚定替代了 re-register**：Cutie 的 2D mask 跟踪在遮挡下仍稳定，用它的 3D 质心直接修正 FP 位置比重新注册更快更可靠

## 影响

无功能影响。`_do_fp_recover` 和相关参数 `fp_divergence_threshold_m`、`fp_divergence_max_count` 已删除。

## 保留原因

未删除 `_do_fp_recover` 方法本体——仅被标注为死代码。如未来需要对已跟踪对象做离线精度恢复（非在线场景），可重新接入。

## 日期

2026-07-12
