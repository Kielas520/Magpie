# 全功能包审计报告（决策层重构后更新版）

> **注意：** 审计于 2026-06-08，部分问题可能已在后续开发中修复。当前状态见 `docs/dev_log/CHANGELOG.md`。
> 
> 审计日期：2026-06-08
> 范围：`src/` 下全部功能包（基于决策层重构 `global_planner` 取代 `action_executor`）
> 说明：历史 `action_executor_pkg` 的问题已随包弃用而移除。

---

## 一、能直接崩溃 / 死锁 / 数据竞争的问题 (P0)

| # | 包 | 位置 | 问题 |
|---|-----|------|------|
| 1 | **global_planner** | `global_planner_node.py` | **多线程数据竞争**：`_on_task` 回调非原子性地修改 `self._acts`、`self._act_index`，而定时器线程 `_state_machine_loop` 无锁读取这些变量，极易引发 `IndexError` 或状态机崩溃。 |
| 2 | **ur_rtde_control** | `ur_rtde_controller_node.py:177-186` | **死锁**：`_ensure_connected()` 内部使用了 `with self._ctrl_lock:`，紧接着调用了同样试图获取 `_ctrl_lock` 的 `_connect_rtde()`，导致线程自锁。 |
| 3 | **magpie_bringup** | ~~`full_pipeline_ur5.launch.py:150-161`~~ | ~~启动错误：Launch 文件仍在启动废弃的 action_executor_pkg~~ → **已修复**：现使用 `global_planner_pkg`。 |
| 4 | **magpie_bringup** | `full_pipeline_ur5.launch.py:22,30` | **启动崩溃**：导入并使用 `get_package_share_path`，ROS2 低版本中会引发异常（应改为 `get_package_share_directory`）。 |
| 5 | **magpie_interfaces** | `CMakeLists.txt:12-20` | **编译崩溃**：硬编码了 Conda Python 3.10 的绝对路径。在非 Conda 环境或 Python 版本不匹配时，会导致编译失败。 |
| 6 | **tracking_pkg** | `local_tracking_node.py:84` | **启动崩溃**：`cv2.TrackerCSRT.create()` 在 OpenCV ≥4.5.1 中已被移至 `cv2.legacy`，运行直接抛出 AttributeError 异常。 |
| 7 | **gripper_pkg** | `robotiq_2f140_node.py:90-93` | **NameError 崩溃**：激活序列中若 `get_status()` 持续返回空（如夹爪无响应），跳出循环后引用未绑定的 `gFLT` 变量导致崩溃。 |
| 8 | **object_pose_pkg** | `calibration_visualizer.py:70-92` | **启动崩溃**：解析手眼标定 JSON 时未加 `try/except` 包裹，若文件格式损坏或缺失键值对直接崩溃。 |

---

## 二、重大设计缺陷与逻辑错误 (P1)

| 包 | 位置 | 问题描述 |
|-----|------|------|
| **global_planner** | `constraint.py` / `global_planner_node.py` | **动态 Z 轴限位未启用**：重构设计的 `Constraint.z_clamp` (基于 XY 距离动态下探 Z 轴) 已实现但**从未被调用**。系统仍在使用静态 Z 轴偏移，未达到重构目的。 |
| **global_planner** | `axis_align.py` / `global_planner_node.py` | **轴对齐算法被架空**：`best_alignment_axis()` 函数虽被导入，但节点代码中**完全没有调用它**。目前仅使用 `ee_down_orientation` 做硬编码的朝向检查。 |
| **foundationpose_pkg** | 整体设计 | **协议完全不匹配**：CLAUDE.md 中已说明，当前代码的 ZMQ 模式（REQ/REP）、命令（init/update）与真实服务器（PUSH/PULL+PUB/SUB, register/track）完全断裂，无法工作。 |
| **vlm_engine_pkg** | `magpie_inference.py:138` | **无 JSON 模式调用**：调用 `self.bot.chat()` 时未传入 `json_mode=True`，导致 LLM 可能返回带有 markdown 格式的不可解析文本，使推理链条静默断裂。 |
| **vlm_engine_pkg** | `chatbot.py:61` | **Token 统计报错**：调用 `tiktoken.encoding_for_model("gpt-5")` 会抛出 KeyError，因为目前并不存在 `"gpt-5"`。 |
| **object_pose_pkg** | `object_pose_algorithm.py:60` | **数据污染**：`roi[roi > 0]` 过滤器未排除 `np.inf` 或 `np.nan`，若传入非法深度值，将污染后续的百分位数计算。 |
| **kalman_predictor** | `kalman6D.py` / `kalman3D.py` | **Q 矩阵错误**：恒定速度模型的过程噪声协方差矩阵（Q）实现有误，丢失了位置与速度的相关性（交叉项全为 0）。 |

---

## 三、死代码与资源泄漏 (P2)

### 3.1 大规模死代码 (可安全删除)

| 包 | 文件/函数 | 说明 |
|-----|-----------|------|
| **global_planner** | `PoseManager.wait_for_pose` | 实现后从未调用。 |
| **global_planner** | `task_parser.validate_act` | 实现后从未调用。 |
| **kalman_predictor** | `kalman3D.py` | 完整的 3D 滤波器实现，从未被任何节点 import。 |
| **tracking_pkg** | `core/multi_tracker.py` | 封装模块已导出但从未被 `local_tracking_node.py` 集成使用。 |
| **tracking_pkg** | `zmq_tracker_interface.py` | 早期遗留，已被 `remote_tracking_node.py` 内联替代。 |
| **vlm_engine_pkg** | `chatbot.py` 部分函数 | `encode_image`, `count_tokens`, `chat_with_metrics` 等功能完全未使用。 |
| **vlm_engine_pkg** | `main.py` | 遗留的独立测试孤本脚本。 |

### 3.2 资源泄漏与性能损耗

| 包 | 位置 | 泄漏内容 |
|-----|------|----------|
| **ur_rtde_control** | `ur_rtde_controller_node.py:538-548` | `destroy_node` 未调用 `self._recv.disconnect()`，仅关闭了 `self._ctrl`。重连时也是直接覆盖旧对象。 |
| **gripper_pkg** | `robotiq_2f140_agent.py:20-36` | `serial.Serial` 对象无任何 `.close()` 调用，析构时也不会释放串口资源。 |
| **tracking_pkg** | `remote_tracking_node.py:244-256` | 初始化失败分支中，未对 `RemoteTracker` 的 ZMQ socket 和 context 执行 destroy，导致句柄泄漏。 |
| **tracking_pkg** | `local/remote_tracking_node.py` | 每个 tick 无条件对整幅画面进行 `.copy()`，且在无 Debug 订阅者时照样执行。 |

---

## 四、杂项与代码卫生 (P3)

- **vlm_engine_pkg**：`config.py` 在未提供 API Key 环境变量时会在 `import` 阶段直接 `raise ValueError`，导致哪怕只想用本地模型也无法运行节点。
- **global_planner**：参数声明中包含了 `move_to_tracking_timeout_sec`，但在实际代码逻辑中并未使用它。
- **object_pose_pkg**：平滑公式 `alpha=0.0` 时退化为完全不用历史数据（理论应为 `1.0` 才完全不用历史数据，或者平滑逻辑边界异常）。
- **ur_rtde_control**：`_execute_cb` 中虽然有 `Exception` 捕获，但动作超时静默退出；且 `_arm_cmd_cb` 的日志部分可能引发频繁 IO 阻塞。
- 全局：部分包的 `package.xml` 依然存在描述为 `"TODO"`，依赖项未补齐（例如 `magpie_bringup` 缺新包依赖）。

---

## 🚀 建议修复优先级

1. **P0 (Blocker) - 必须立即修复：**
   - 修复 `global_planner_node.py` 的多线程锁竞争，保护 `_acts` 及其索引。
   - 修复 `ur_rtde_controller_node.py` 锁重入死锁。
   - 更新 `full_pipeline_ur5.launch.py` 以启动 `global_planner` 节点，并移除废弃的包调用。
   - 修复 `cv2.TrackerCSRT_create()` OpenCV 版本兼容性导致崩溃。
2. **P1 (Critical) - 核心功能补全：**
   - 将 `Constraint.z_clamp` 及 `best_alignment_axis` 集成回 `global_planner` 控制流，兑现重构设计。
   - 在 `vlm_engine_pkg` LLM 调用处追加 `json_mode=True`。
   - 彻底修复 `foundationpose_pkg` 的 ZMQ 协议。
3. **P2/P3 - 代码清理：**
   - 清理提及的近千行死代码，释放未关闭的 Socket 与串口资源。
