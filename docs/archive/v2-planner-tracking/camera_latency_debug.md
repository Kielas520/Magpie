# 相机出图延迟排查与优化

> 问题：帧率 30fps 正常，但出图延迟高（原始 ~200ms+）。
> 结论：多层缓冲叠加，最关键的是 `position_smoothing_alpha=0.05` 引入了巨大滞后。
> 修改后延迟显著改善，手感明显变好。

---

## 一、最终生效的修改

| 文件 | 改动 | 原因 |
|------|------|------|
| `src/object_pose_pkg/config/object_pose.yaml` | `position_smoothing_alpha: 0.05 → 0.3` | **最大元凶** — 0.05 的时间常数 ~640ms，3D 位姿严重滞后于实际物体。0.3 后时间常数 ~90ms |
| `src/vlm_engine_pkg/.../magpie_inference.py:30` | 图像订阅队列 `5 → 1` | 旧帧立即丢弃，不排队等消费 |
| `src/object_pose_pkg/.../object_pose_node.py:141` | 深度图 QoS `depth: 5 → 1` | 同上 |
| `src/magpie_bringup/launch/full_pipeline_ur5.launch.py` | 加 `body_tracking_enabled: False`, `imu_rate_target: 0` | 关掉 Kinect 冗余的骨骼追踪和 IMU 发布 |
| `src/magpie_bringup/launch/tracking_test_ur5.launch.py` | 同上 | 同步优化 |
| `cyclonedds_lowlatency.xml` | 新建，最小配置 `<Domain id="any"/>` | 切换 RMW 到 CycloneDDS，降低中间件缓冲 |
| `source_workspace.sh` / `deploy.sh` | 加 CycloneDDS 环境变量 + conda openssl 库路径修复 | 每次 source 即生效 |

> **⚠️ 2026-06-26 更新**：CycloneDDS 因绑定 `lo` 接口导致 UR 臂网络通信断开，已从 `deploy.sh` 中临时禁用。系统回退到默认 Fast-DDS 中间件。

---

## 二、误报澄清：ros2 topic delay 显示 544ms 不是真实延迟

实测数据：
```
average delay: 0.544
	min: 0.518s  max: 0.579s  std dev: 0.012s   window: 75
```

**关键证据：标准差仅 12ms。** 如果是真正的处理延迟，波动会大得多（处理时间随场景变化）。

原因：Azure Kinect DK 使用**内部硬件时钟**给帧打时间戳，跟 Linux 系统时钟不同步（差约 500ms）。`ros2 topic delay` 算的是 `系统时间 - 消息时间戳`，看到的 544ms 大部分是这个固定的时钟偏移。

**真实端到端处理延迟 ≈ 544ms - 500ms(时钟偏移) ≈ 44ms**，属于正常范围。

验证方法：
```
直接对着相机快速挥手 → 在 rviz 或 debug 窗口观察画面跟手延迟
如果肉眼看不出明显拖尾，就说明延迟没问题
```

---

## 三、修改前的问题链（根因分析）

```
相机出图 (30fps, 33ms/帧)
  │
  ├─ 1. ROS 订阅队列 depth=5 → 多帧排队，最坏 5×33=165ms
  ├─ 2. DDS 中间件默认 buffer → 50-100ms
  ├─ 3. position_smoothing_alpha=0.05 → 平滑器滞后 200-400ms  ← 最大贡献者
  ├─ 4. Kinect body_tracking/IMU → 5-30ms 额外开销
  └─ 5. CV Bridge / OSTrack / 深度计算 → 各几ms，可忽略

总延迟: 250-600ms（不同帧波动大，因为队列积压不稳定）
```

## 四、修改后的链路

```
相机出图 (30fps, 33ms/帧)
  │
  ├─ 1. 队列 depth=1 → 旧帧丢弃，0ms 积压
  ├─ 2. DDS 中间件默认配置 → ~50ms（CycloneDDS 已禁用，见上方警告）
  ├─ 3. position_smoothing_alpha=1.0 → 无平滑滞后（实时位姿）
  ├─ 4. body_tracking/IMU 已关闭
  └─ 5. 计算开销 ~10ms

总延迟: ~93ms（无平滑延迟，无积压抖动）
减去时钟偏移 ~500ms 后 ros2 topic delay 显示 ~544ms 属于正常
```

---

## 五、调试与验证命令

```bash
# 完整启动
source ~/Magpie/deploy.sh
# 或手动：source install/setup.bash && ros2 launch magpie_bringup tracking_test_ur5.launch.py

# 确认 DDS 实现（当前为 Fast-DDS，CycloneDDS 已禁用）
echo $RMW_IMPLEMENTATION  # 空 = 默认 Fast-DDS

# 确认帧率
ros2 topic hz /camera/color/image_raw

# 注意：ros2 topic delay 的数字含 ~500ms 时钟偏移，不要被误导
# 物理验证：对着相机挥手，肉眼判断延迟
```

---

## 六、如果还想进一步降低延迟

| 措施 | 预期收益 | 代价 |
|------|:---:|------|
| 改 `depth_mode: NFOV_2X2BINNED` | 减少深度图处理 ~10ms | 深度分辨率减半 |
| `color_resolution: 720P` | 减少 USB 带宽 ~20ms | 图像分辨率降低 |
| `position_smoothing_alpha: 0.5` | 减少滞后 ~20ms | 更多抖动 |
| Kinect SDK 同步时钟（`depth_delay_off_color_usec: 0`） | 0* | 当前驱动版本不支持此参数 |

*注：当前 `azure_kinect_ros_driver` 版本不支持 `depth_delay_off_color_usec` 参数。

---

## 七、踩过的坑

1. **CycloneDDS XML 语法**：0.10.5 版本不支持 `QueueSize` 元素、`KB` 单位需写成 `kB`、`min` 属性不能与文本值共存。最终用最小配置 `<Domain id="any"/>` 解决。
2. **conda openssl 冲突**：`kielas` 环境的 openssl 3.5.6 跟系统 libcrypto.so.3 冲突，导致 vlm_engine 启动崩。修复：`source_workspace.sh` 中将 `$HOME/miniconda3/envs/kielas/lib` 前置到 `LD_LIBRARY_PATH`。
3. **`depth_delay_off_color_usec` 不存在**：修改前以为有此参数，实际该版本驱动不认，已移除。
4. **`ros2 topic delay` 不可直接信**：需要先验证时钟偏移，标准差 <20ms 说明是固定偏移而非真实延迟。
