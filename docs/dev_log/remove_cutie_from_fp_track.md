# Remove Cutie from FP track_one init_pose

**日期**: 2026-07-10
**原因**: Cutie 的 3D 坐标（mask 重心 + 深度）测量的是物体前表面，而非几何中心，导致 ~20cm Z 方向偏差。这个偏差通过 `init_pose` 传染给 FP track_one，再经过 Kalman 融合后输出偏前的位姿。

## 改动点

### 1. ObjectSession：删除 `cutie_pos_at_last_fp` 和 `fp_divergence_count`

- `cutie_pos_at_last_fp` 仅用于计算 Cutie 位移 delta 传给 init_pose，不再需要
- `fp_divergence_count` 基于 FP 与 Cutie 的位置对比做发散检测，去掉 Cutie 后无意义

### 2. 参数：删除 `fp_divergence_threshold_m` 和 `fp_divergence_max_count`

### 3. `_do_fp_track`：init_pose 直接传 `sess.last_fp_pose`

**之前：**
```python
cutie_now = cutie_snapshot
init_pose = None
if sess.last_fp_pose is not None and cutie_now is not None:
    delta = cutie_now - sess.cutie_pos_at_last_fp
    init_pose = sess.last_fp_pose.copy()
    init_pose[:3, 3] += delta
```

**之后：**
```python
init_pose = sess.last_fp_pose
```

同时删除 `cutie_snapshot` 参数、`cutie_pos_at_last_fp` 赋值和发散检测。

### 4. 调用处：不再抓取 `cutie_snap` 传入

tracking loop 中直接调 `_do_fp_track(rgb, depth, K, stamp)`。

### 5. `_do_fp_recover`：清理 Cutie 相关状态更新

删除 `sess.cutie_pos_at_last_fp = sess.cutie_last_pos`。

### Cutie 保留的功能
- Cutie mask 跟踪（用于 debug_mask 可视化）
- `/object_pose/cutie_pos` 发布（Kalman 仍可独立使用）
- `_do_fp_recover` 中的 mask 传给 FP register（注册时仍需 mask）
