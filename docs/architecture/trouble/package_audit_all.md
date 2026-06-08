# 全功能包审计报告（Action 机制外所有问题）

> 审计日期：2026-06-07
> 范围：`src/` 下全部 10 个功能包
> 排除：`docs/architecture/trouble/tracking_defect_analysis.md` 已记录的 8 个 Action 机制问题

---

## 一、能直接崩溃 / 死锁的问题

| # | 包 | 位置 | 问题 |
|---|-----|------|------|
| 1 | **ur_rtde_control** | `ur_rtde_controller_node.py:136-142` | **死锁**：`_ensure_connected()` 持有 `_ctrl_lock` 又调用 `_connect_rtde()` 再次争夺同一把非可重入锁，调用线程自锁 |
| 2 | **magpie_bringup** | `full_pipeline_ur5.launch.py:22,30` | **启动崩溃**：导入 `get_package_share_path`，该函数不存在；正确 API 是 `get_package_share_directory` |
| 3 | **magpie_interfaces** | `CMakeLists.txt:12-20` | **编译崩溃**：硬编码 Conda Python 3.10 路径（`libpython3.10.so`、`python3.10`、`cpython-310`），非 Conda 或 Python 非 3.10 直接编译失败 |
| 4 | **tracking_pkg** | `local_tracking_node.py:84` | **启动崩溃**：`cv2.TrackerCSRT.create()` 在 OpenCV ≥4.5.1 已移至 `cv2.legacy`，正确写法是 `cv2.legacy.TrackerCSRT_create()` |
| 5 | **object_pose_pkg** | `object_pose_algorithm.py:60` | **数据污染**：`roi[roi > 0]` 过滤器不排除 `np.inf`，Inf 深度值进入 `np.percentile` 计算，污染 3D 坐标 |
| 6 | **object_pose_pkg** | `calibration_visualizer.py:70-92` | **启动崩溃**：`_load_and_publish_calibration()` 无 try/except，JSON 格式错误或缺少 `position`/`orientation` 键直接崩节点 |
| 7 | **gripper_pkg** | `robotiq_2f140_node.py:109-111` | **NameError**：当 `get_status()` 持续返回 None（夹爪无响应）时，`gSTA`/`gFLT` 从未绑定，引用时 `NameError` 崩溃 |
| 8 | **object_pose_pkg** | `object_pose_node.py:207/348-353` | **TF 链静默断裂**：标定 TF 为 `base_link→camera_frame`（参数），深度图 `header.frame_id` 可能为 `camera_depth_optical_frame`，如不一致所有 TF lookup 静默失败 |
| 9 | **object_pose_pkg** | `object_pose_node.py:174-186` | **内参永冻**：`CameraInfo` 首次到达后设置 `_fx` 等，之后所有 `CameraInfo` 被 `else: return` 静默忽略；运行时标定/换相机后使用旧内参 |
| 10 | **object_pose_pkg** | `object_pose_node.py:302-303` | **零焦距未检测**：只检查 `_fx is None`，不检查 `_fx == 0.0`；零焦距 `CameraInfo` 使除法无提示归零 |

---

## 二、死代码（可删除）

### 大规模死代码

| 包 | 文件 | 行数 | 说明 |
|-----|------|------|------|
| **action_executor** | `executors/atomic_actions.py:465-628` | 163 行 | `execute_move_to_new` 与 `execute_move_to` **100% 逐字重复**，注释称"细节略有调整"实则毫无差异，无任何调用者 |
| **kalman_predictor** | `kalman3D.py` 全部 | 175 行 | 完整 `Kalman3D` 类，从未被任何文件 import |
| **tracking_pkg** | `core/multi_tracker.py` 全部 | 85 行 | `MultiTrackerModule` 已导出但从未集成到 `local_tracking_node.py` |
| **tracking_pkg** | `zmq_tracker_interface.py` 全部 | 84 行 | `RemoteTracker` 类被 `remote_tracking_node.py` 内联重写，此文件无 ZMQ 超时、无重试逻辑，是早期残留版本 |
| **object_pose_pkg** | `object_pose_manager.py:18-34` | 17 行 | `ArmMotionCommander` / `GripperController` 两个空壳类，无任何导入 |

### 函数级死代码

| 包 | 函数/变量 | 位置 |
|-----|-----------|------|
| **action_executor** | `_call_execute_pose_action()` | `action_executor_node.py:357-366` |
| **action_executor** | `move_to_grip_z_offset` 参数（声明但从不读取） | `action_executor_node.py:42,75` |
| **action_executor** | `objs` dict（解析后只打日志不用） | `action_executor_node.py:226,230` |
| **action_executor** | `has_pose()` / `clear_cache()` / `get_all_objects()` | `object_pose_manager.py:135-201` |
| **action_executor** | `import time` / `from rclpy.time import Time` / `from rclpy.duration import Duration` | `action_executor_node.py:13,20,21` |
| **vlm_engine_pkg** | `encode_image()` / `count_tokens()` / `chat_with_metrics()` / `clear_history()` | `vlm_core/chatbot.py:25-28,59-63,137-174` |
| **vlm_engine_pkg** | `_stop_tracking()` | `magpie_inference.py:185-210` |
| **vlm_engine_pkg** | `IMG_TO_BBOX` / `IMG_TO_BBOX_NORM` 导入后未使用 | `vlm_core/config.py:3` |
| **vlm_engine_pkg** | `main.py` 独立孤本脚本 | `vlm_core/main.py` |
| **kalman_predictor** | `quat_to_euler()` / `euler_to_quat()`（kalman3D 和 kalman6D 各一份完全重复） | `kalman3D.py:146-189` / `kalman6D.py:194-226` |
| **object_pose_pkg** | `object_debug_pub` publisher（创建后从未 publish） | `object_pose_node.py:148-152` |
| **voice_command_pkg** | `_timer_callback`（timer_period=0 永不被创建） | `voice_command_node.py:49-68` |
| **ur_rtde_control** | `import numpy as np`（从未使用） | `ur_rtde_controller_node.py:17` |
| **ur_rtde_control** | `from rclpy.duration import Duration`（从未使用） | `ur_rtde_controller_node.py:22` |

**合计：可安全删除 ~530 行。**

---

## 三、参数声明与使用不符

| 包 | 参数名 | 声明位置 | 问题 |
|-----|--------|----------|------|
| **action_executor** | `move_to_grip_z_offset` | `action_executor_node.py:42,75` | 声明后从未在代码中使用；grip 下降量在 `atomic_actions.py:708` 写死 `0.16` |
| **action_executor** | `ee_down_orientation` | `action_executor_node.py:65-68` vs YAML 配置 | **代码默认** `[0.500, 0.691, 0.433, 0.291]`（~90° 旋转）；**YAML 默认** `[0.0, 1.0, 0.0, 0.0]`（Y 轴 180° 翻转）——两个默认值代表完全不同姿态 |
| **ur_rtde_control** | `speed` | 代码 `0.25` vs YAML `0.50` vs launch `0.50` | 三处默认值不一致 |
| **ur_rtde_control** | `timeout_sec` | 代码 `30.0` vs README `10.0` | 文档声称值与代码实际值不同 |
| **kalman_predictor** | `r_z` | 代码默认 `0.01` vs YAML 默认 `0.015` | 两处默认值互相矛盾 |
| **object_pose_pkg** | `position_smoothing_alpha` | 文档说"越小越平滑"但 `alpha=0.0` 实为零平滑 | EMA 公式 `alpha*current + (1-alpha)*prev`，`alpha=0` 时恒等于 `current`（无平滑） |

---

## 四、Kalman 滤波器数学错误

### Q 矩阵错误（kalman6D.py 和 kalman3D.py）

**文件**：`kalman6D.py:99-116`，`kalman3D.py:71-77`

恒定速度模型正确的 Q 矩阵（piecewise-white noise）：

```
Q_pos = σ² * | dt³/3   dt²/2 |
              | dt²/2   dt    |

Q_vel = σ² * | dt³/3   dt²/2 |
              | dt²/2   dt    |
```

当前代码：

```
Q[i,i] = (noise * dt)²    // 仅对角项，零交叉协方差
Q[i,j] = 0                // 位置-速度相关性完全丢失
```

**后果**：滤波器与运动模型不一致，估计不最优。

### Euler 角 + 加性 EKF 本质缺陷

- `kalman6D.py:33,49-53`：Euler 角速率（`vroll`, `vpitch`, `vyaw`）**不是物理角速度**。恒定角速度在世界系下表现为时变 Euler 角速率
- `kalman6D.py:183`：代码注释明确承认旋转前馈**故意未启用**（"避免欧拉角万向锁和超调"），6 个旋转状态仅做平滑不做预测
- `kalman6D.py:140-145`：测量 innovation 做了 `[-π,π]` 包裹，但**状态**（`X[6],X[8],X[10]`）从不包裹，角度可漂移至任意大值

**结论**：名义 12-state EKF 实际为 6-state（位置）+ 6 个仅平滑的废物状态。

### 数值稳定性

| 文件 | 行 | 问题 |
|------|-----|------|
| `kalman6D.py` | 8 | `@njit(fastmath=True)` — 可能重排浮点运算导致非对称 P 矩阵 |
| `kalman6D.py` | 16 | `np.linalg.solve(S, Y)` 无 S 条件数检查，P 膨胀期可能奇异 |
| `kalman3D.py` | 98 | 使用 `np.linalg.inv(S)` 而非 `np.linalg.solve()`（更不稳定） |
| `kalman6D.py` | 147 | `_fast_ekf_update_inplace` 返回 `False`（马氏距离超阈值）但调用者从不检查，异常观测被静默丢弃且 `frame_count` 依旧递增 |

---

## 五、资源泄漏

| 包 | 位置 | 泄漏内容 |
|-----|------|----------|
| **ur_rtde_control** | `ur_rtde_controller_node.py:328-335` | `self._recv` 从不 `disconnect()`，`destroy_node` 只关 `self._ctrl` |
| **ur_rtde_control** | `_connect_rtde():102-105` | 重连时旧 `self._recv` 不关闭直接覆盖 |
| **gripper_pkg** | `robotiq_2f140_agent.py:20-36` | `serial.Serial` 无 `close()` / `__del__` / 上下文管理器 |
| **gripper_pkg** | `robotiq_2f140_node.py:40` | 重试定时器无 `cancel()` |
| **tracking_pkg** | `remote_tracking_node.py:244-256` | tracker init 失败分支中当前 `RemoteTracker` 的 ZMQ context+socket 未 `destroy()` |
| **tracking_pkg** | `remote_tracking_node.py:20` | 每个 `RemoteTracker` 创建单独 `zmq.Context()`，N 个物体 = N 个 I/O 线程 |
| **vlm_engine_pkg** | `chatbot.py:19` | `httpx.Client` 连接池从不 `close()` |

---

## 六、无锁并发读写（均可触发 RuntimeError）

| 包 | 文件:行 | 共享结构 | 读方 | 写方 |
|-----|---------|----------|------|------|
| **action_executor** | `object_pose_manager.py:55` | `pose_cache` dict | `get_pose()` / `has_pose()` | `_pose_callback()` |
| **object_pose_pkg** | `object_pose_node.py:111-115` | `_object_poses` dict | `_timer_publish_object_tfs()` | `_on_sync_data()` |
| **object_pose_pkg** | `object_pose_algorithm.py:133-140` | `object_poses` dict | `prune_timeout()` 迭代时直接 `del` |
| **vlm_engine_pkg** | `magpie_inference.py:55-59` | `current_tracking_session_ids` list | `tracking_response_callback`（异步） | `tracking_response_callback`（异步） |

---

## 七、串口/Modbus 通信无验证

**gripper_pkg / robotiq_2f140_agent.py**：

| 函数 | 行 | 缺失验证 |
|------|-----|----------|
| `_write_fc16` | 50 | 写入后读取 8 字节响应，但**CRC 不验证**、不检查从站地址/功能码/异常码 |
| `_read_fc3` | 60-64 | 读取后**CRC 不验证**、不检查从站地址/功能码/异常码 |
| `_read_fc3` | 63 | 循环范围 `(len-5)//2 + 1` 多了 `+1`，多读一个 CRC 字节当寄存器 |
| `_open` | 28 | 串口断开后 `self.ser` 永不设为 `None` → 永远无法重连 |
| 激活 | `robotiq_2f140_node.py:72` | 超时 1s 远低于 Robotiq 2F-140 首次上电自标定需 5s |

---

## 八、foundationpose_pkg 协议完全不匹配

CLAUDE.md 标注"设计阶段，尚未修改代码"。当前代码与真实 FoundationPose 服务器完全断裂：

| 项目 | 当前代码 | 真实服务器 |
|------|----------|-----------|
| ZMQ 模式 | `zmq.REQ`（同步请求-回复） | `PUSH/PULL`（发帧）+ `PUB/SUB`（收结果）双 socket |
| 命令协议 | `init` / `update` / `release` + session_id | `register` / `track` / `reset` + per-object |
| 端口 | 单端口 `tcp://127.0.0.1:5555` | 需要两个地址：`zmq_push_addr` + `zmq_sub_addr` |

**缺失的计划文件**（CLAUDE.md 第 3 节列出但未创建）：
- `foundation_pose_bridge.py`（核心桥接模块）
- `fp_prompts.py`
- `types.py`
- `foundation_pose_vlm.launch.py`
- `fp_params.yaml`

---

## 九、LLM 调用链问题

| 文件:行 | 问题 |
|---------|------|
| `chatbot.py:123` | `client.chat.completions.create()` **零 try/except**——网络故障/429/5xx/超时直接抛到 `command_callback` |
| `magpie_inference.py:140` | `chat()` 调用时 **`json_mode` 未启用**——LLM 返回裸文本，后续 `json_loads` 大概率返回 None，整个请求静默失败 |
| `config.py:12-16` | `TONGYI_API_KEY` 环境变量未设时**整个模块导入时报错**——连本地 vLLM 配置都无法加载 |
| `config.py:22,28,35` | 三个 LLM 后端 URL 均为硬编码内网 IP（`192.168.1.68`、`192.168.10.242`） |
| `chatbot.py:30-46` | `extract_json()` 不处理 Markdown code fences（`` ```json ... ``` ``） |
| `chatbot.py:48-57` | `json_loads()` 返回值不做类型检查——若 LLM 返回 JSON string，`.get("objs")` 触发 `AttributeError` |
| `magpie_inference.py:124,131` | `time.sleep(2)` + `time.sleep(1)` 阻塞 service 回调 3 秒 |
| `magpie_inference.py:119-124` | 每次命令（包括纯对话查询）都强制执行 grasp_pose，不合理 |

---

## 十、其他分散问题

### ur_rtde_control_pkg

| 位置 | 问题 |
|------|------|
| — | 无并发 goal 防护：两个 `_execute_cb` 可同时调用 `ctrl.moveL()` |
| `ur_rtde_controller_node.py:239` | `moveL` 无 `blend` 参数，连续 moveL 可能不停止直接过渡 |
| `ur_rtde_controller_node.py:254,321` | `stopL` 和 `isSteady` 调用未被 try/except 包裹 |
| `ur_rtde_controller_node.py:153-154` | RTDE 读失败静默吞异常——连接劣化无感知 |
| `ur_rtde_controller_node.py:116-117` | 重连时 `self._ctrl`/`self._recv` 赋值非原子，读者可见不一致状态 |
| `ur_rtde_controller_node.py:317` | `time.sleep(0.05)` 在 action 回调内阻塞 executor 线程，运动期间 joint_states/TF 停止发布 |
| `ur_rtde_controller_node.py:184` | `child_frame_id` 硬编码 `"right_arm_flange_link"`，无参数 |
| `ur_rtde_controller_node.py:313` | `fb.progress = max(0, 1-dist)` 不是真正的 0→1 进度 |
| `ur_rtde_controller_node.py:328-335` | `destroy_node` 不 abort 飞行中的 goal、不销毁 timer |
| `ur_rtde_controller_node.py:41-50` | 四元数转轴角前不做归一化 |

### object_pose_pkg

| 位置 | 问题 |
|------|------|
| `object_pose_node.py:384-385` | 回退标定用 `mic_link→camera_link`，语义令人困惑（麦克风坐标系？） |
| `object_pose_node.py:411` | TF lookup 用 `timestamp=0`（最新可用），动摄像头下有时序错配 |
| `object_pose_node.py:422-426` | TF lookup 用裸 `except Exception` 而非具体 TF2 异常 |
| `object_pose_node.py:324` | 注释称"每 50 帧打印一次"，代码用 `% 30 == 0` |
| `object_pose_marker_node.py:70` | 对象列表变化时无 `DELETE`/`DELETEALL` marker 操作，RViz 可能显示残影 |
| `calibration_visualizer.py:103-104` | 视锥使用 `sin(x)≈x` 近似（非 `tan`），72° FOV 下约 15% 几何误差 |
| `calibration_visualizer.py:135-137` | `from geometry_msgs.msg import Point` 写在 for 循环内 |
| `deproject_to_3d` 逻辑 | 三份重复实现（`object_pose_algorithm.py`、`object_pose_node.py`、`vlm_test_sim.py`） |
| `package.xml` | 缺 `numpy`/`scipy`/`opencv-python` 显式依赖 |

### tracking_pkg

| 位置 | 问题 |
|------|------|
| 本地节点 | CSRT 跟踪器一旦 `update()` 返回 False 后永不复原，无连续失败计数和自动移除 |
| `local_tracking_node.py:134` / `remote_tracking_node.py:304` | 每 tick 无条件全帧 `copy()`（6MB），不检查 debug_image 是否有订阅者 |
| `remote_tracking_node.py` | 同一帧对 N 个物体 JPEG 编码 N 次 |
| 两个节点 | 全部 topic/service 名硬编码：`/camera/color/image_raw`、`/tracking/start`、`/tracking/result` 等 |
| `remote_tracking_node.py:19,144` vs YAML | ZMQ 地址三处默认值互相矛盾（`192.168.50.90` vs `192.168.1.90`） |
| `local_tracking_node.py` | 无 `tracker_type` 参数——用户不能切换到更快的 KCF 跟踪器 |
| 两个节点 | `_timer_callback` 48 行逻辑在两个节点 ~95% 重复 |
| 两个节点 | `main()` 函数在两个节点 ~90% 重复 |

### kalman_predictor

| 位置 | 问题 |
|------|------|
| `kalman_predictor_node.py:123-124` | `publish_rate=0` 时 `1.0/0` → `ZeroDivisionError` 崩溃 |
| `kalman_predictor_node.py:256` | `abs(hash(name)) % 2147483647` ——Python hash 随机化导致 marker ID 跨启动不稳定 |
| `kalman_predictor_node.py:205,237` | `"base_link"` 硬编码，无 TF2 监听、无坐标变换 |
| `kalman_predictor_node.py:297` | `_observed.clear()` 在 `_timer_cb` 末尾而非开头——若定时器先于订阅回调调度则全触发 blind prediction |
| `kalman6D.py` / `kalman3D.py` | 滤波器类无任何日志，发散/异常无感知 |
| `package.xml` | 描述和 license 均为 `"TODO"`；缺 `numba`、`visualization_msgs` 依赖 |
| `test/` 目录 | 三个测试文件仅为 ROS2 模板 linter，零功能测试 |

### action_executor_pkg（Action 机制外）

| 位置 | 问题 |
|------|------|
| `action_executor_node.py:309-317` | 未知 action 类型被 skip 后仍计入 `actions_executed` 计数 |
| `action_executor_node.py:268,277,etc` | `result_json=""` 不是合法 JSON（应为 `"{}"`） |
| `action_executor_node.py:38-68` | 27 个参数全部缺 `ParameterDescriptor`，`ros2 param describe` 看不到描述和范围 |
| `action_executor_node.py:103,108` | 旧参数迁移用硬编码阈值检测覆盖，改默认值即静默断裂 |
| `action_executor_node.py:192-195` | `_green()` 往日志注入 ANSI 转义码，污染日志文件 |
| `object_pose_manager.py:161/118` | `wait_for_pose` 用 `time.monotonic()`，`get_pose` 用 ROS clock——不同时域 |
| `atomic_actions.py:114,133` | TF lookup 超时硬编码 1.0s/0.2s |
| `atomic_actions.py:131,645,719` | `"right_arm_flange_link"` 硬编码 3 处，无参数 |
| `atomic_actions.py:739` | 日志称"下降 0.10m"但代码用 `0.16` |
| `atomic_actions.py:119,135,661,727` | 裸 `except Exception` 过于宽泛（吞 KeyboardInterrupt/SystemExit） |
| `__init__.py` | 导出死代码 `execute_move_to_new` |
| `package.xml` | 缺 `tf2_ros` 依赖 |

### gripper_pkg

| 位置 | 问题 |
|------|------|
| `robotiq_2f140_node.py:177` | `gripper_callback` 内 `time.sleep(0.3)` 阻塞 ROS 回调线程 |
| `robotiq_2f140_node.py:66` | 激活在构造函数内同步阻塞，加异常后因 `self.gripper` 已非 None 永不重试 |
| `robotiq_2f140_node.py:149-150,156-157` | 两个 `except Exception: pass` 完全静默 |
| `robotiq_2f140_node.py:194-207` | 只捕获 `KeyboardInterrupt`，SIGTERM 时不清理夹爪和串口 |
| `robotiq_2f140_agent.py:72-73` | 速度和力夹到 `[0,255]` 但不验证有效下限（夹爪 <20 或 <30 不动作） |
| 6 处 | `.warn()` 已弃用，应改为 `.warning()` |
| `README.md` | 列出不存在的文件：`gripper_node.py`、`claw_agent.py`、`dexterous_hand_float64_gripper_node.py` |

### vlm_engine_pkg（如第九节未覆盖）

| 位置 | 问题 |
|------|------|
| `magpie_inference.py:36` | `ReentrantCallbackGroup` 允许多次并发 `command_callback`——无请求排队/限流 |
| `magpie_inference.py:176-182` | service 响应返回 `success=True` 后才异步调用 action executor——动作可能最终失败但调用者无感知 |
| `chatbot.py:61` | `tiktoken.encoding_for_model("gpt-5")` 必然 `KeyError` |
| `setup.py:40` | 声明 `publisher_image = vlm_engine_pkg.publisher_image:main` 入口点但模块不存在 |
| `config/vlm_engine.yaml` | 内容仅为 `{}` |
| `package.xml` | 描述和 license 为 `"TODO"` |

### magpie_bringup

| 位置 | 问题 |
|------|------|
| `full_pipeline_ur5.launch.py:34` | `robot_ip` 默认值 `192.168.10.174` 硬编码 |
| `full_pipeline_ur5.launch.py:30-31` | 标定 JSON 硬编码 `2026-06-06_21-18-06` 日期文件名 |
| `package.xml` | `ur_rtde_control_pkg` / `gripper_pkg` 未列为依赖 |
| `package.xml:14,19,20` | `joint_state_publisher_gui` / `robot_state_publisher` / `rviz2` 列为依赖但 launch 未使用 |
| `README.md:30-32` | 文档参数名 `rtde_speed`/`rtde_accel` 与 launch 实际 `speed`/`acceleration` 不一致 |
| `config/ur_servo.yaml` | 整个文件无消费者 |
| `config/ur5.srdf` | 整个文件无消费者 |
| `CMakeLists.txt:9-11` | 安装不存在的 `json/` 目录 |

### magpie_interfaces

| 位置 | 问题 |
|------|------|
| `StartTracking.srv:4` | `float32[] bboxes` 格式无文档说明 |
| `InferenceResult.msg:1-3` | 中文注释仅人类可读，运行时不可获取 |
| `package.xml:5` | 版本 `0.0.0` vs `magpie_bringup` 的 `0.0.1` |
| `package.xml:7` | 维护者邮箱 `happydrones123@gmail.com` vs 其他包 `zhouxiaoming@tsingtec.com` |

### voice_command_pkg

| 位置 | 问题 |
|------|------|
| `voice_command_node.py:47` | `get_command_text_from_voice()` 直接 `raise NotImplementedError`——全包为桩 |
| `voice_command_node.py:75` | `wait_for_service(timeout_sec=1.0)` 过短，启动时大概率超时 |
| `voice_command_node.py:89` | 异常吞 traceback，无法定位 VLM 失败原因 |
| `voice_command.launch.py` | 未集成进 `full_pipeline_ur5.launch.py` |
| `config/voice_command.yaml` | 内容仅为 `{}` |
| `test/test_pep257.py:22` | PEP257 lints 当前目录而非源码目录 |
| `package.xml` | 描述和 license 为 `"TODO"` |

---

## 按严重性排序的修复优先级

### P0 — 不修就跑不起来 / 会崩溃

1. magpie_bringup：`get_package_share_path` → `get_package_share_directory`
2. magpie_interfaces：删除 CMakeLists 中的 Conda Python 硬编码路径
3. ur_rtde_control：修复 `_ensure_connected` 锁自死
4. tracking_pkg：`cv2.TrackerCSRT.create()` → `cv2.legacy.TrackerCSRT_create()`
5. object_pose_pkg：`get_depth_in_bbox` 过滤 `np.inf`
6. object_pose_pkg：calibration_visualizer JSON 异常处理
7. gripper_pkg：修复 unbound `gSTA`/`gFLT` NameError
8. action_executor / object_pose / vlm：所有无锁 dict 添加 `threading.Lock`

### P1 — 功能正确性

9. kalman_predictor：修复 Q 矩阵公式
10. foundationpose_pkg：对齐 ZMQ 协议和命令协议
11. vlm_engine_pkg：LLM API 调用加异常处理
12. vlm_engine_pkg：`json_mode=True`
13. gripper_pkg：加 Modbus CRC 验证
14. object_pose_pkg：修复 `alpha=0` 语义
15. action_executor：`move_to_grip_z_offset` 参数生效或删除
16. ur_rtde_control：加并发 goal 防护

### P2 — 资源与性能

17. ur_rtde_control / gripper / tracking / vlm：修复所有资源泄漏
18. tracking_pkg：去重复帧 JPEG 编码
19. tracking_pkg：debug 帧 copy 前检查订阅者
20. object_pose_pkg：TF 批量化发布

### P3 — 代码卫生

21. 删除全部 530 行死代码
22. 全局 `.warn()` → `.warning()`
23. 添加 `ParameterDescriptor`
24. 统一中英文日志
25. 补全 `package.xml` 缺失依赖
