# 技术栈全景图（按链路分层）

> 读完本文，你会知道自己缺什么技能、每项技术在哪一层用到、以及在这个项目里学到什么深度。

---

## 总览：九层技术栈

```
┌─────────────────────────────────────────────────┐
│ ⑨ 仿真与可视化  │ Isaac Sim, URDF/Xacro, RViz2 │ 了解即可
├─────────────────────────────────────────────────┤
│ ⑧ 动作执行      │ ROS2 Action, JSON, 状态机     │ 会用
├─────────────────────────────────────────────────┤
│ ⑦ 机械臂控制    │ Piper SDK, CAN, Ruckig, IK/FK │ 了解原理
├─────────────────────────────────────────────────┤
│ ⑥ 夹爪控制      │ Modbus RTU, 串口通信          │ 了解
├─────────────────────────────────────────────────┤
│ ⑤ 3D 位姿估计   │ TF2, 相机内参, 反投影, 滤波   │ 理解核心算法
├─────────────────────────────────────────────────┤
│ ④ 视觉追踪      │ OpenCV (CSRT), ZMQ, 多线程    │ 会用
├─────────────────────────────────────────────────┤
│ ③ VLM / AI 层   │ OpenAI API, LLM, Prompt Eng.  │ 理解调用方式
├─────────────────────────────────────────────────┤
│ ② 相机驱动层    │ Orbbec SDK, ROS 相机话题       │ 会用
├─────────────────────────────────────────────────┤
│ ① ROS 2 基础层  │ rclpy, colcon, launch, QoS     │ 必须熟练掌握
└─────────────────────────────────────────────────┘
```

---

## 第①层：ROS 2 基础——你必须熟练掌握

这是整个项目的骨架，所有包都在 ROS 2 之上。

### 在这个项目里你实际接触的

| 概念 | 哪里用到 | 频率 |
|------|----------|------|
| **Node** (`rclpy.node.Node`) | 每个包的主节点 | 每个文件 |
| **Publisher / Subscriber** | 所有话题通信 | 处处 |
| **Service (Server + Client)** | VLM 指令、追踪启动/停止 | vlm_engine, tracking |
| **Action (Server + Client)** | 任务执行、末端位姿控制 | action_executor, piper, ruckig |
| **参数系统** (`declare_parameter`, `get_parameter`) | 所有节点配置 | 处处 |
| **Launch 文件** (Python) | 启动整套系统 | object_pose/launch/, piper/launch/ |
| **QoS 配置** | 深度图、追踪结果 | object_pose, tracking |
| **MultiThreadedExecutor** | 需要并发处理回调 | vlm_engine, piper, action_executor |
| **ReentrantCallbackGroup** | Action 和 Service 可重入 | action_executor, piper |
| **colcon build** | 编译 | 每次改代码 |
| **ament 包管理** (package.xml, setup.py) | 依赖声明 | 每个包 |

### Action 是这个项目里最重要的 ROS 2 概念

Action = 带有反馈和结果的长时间任务。比你熟悉的 Service（一问一答）多了一个"进度报告"通道。

```python
# 发送方 (vlm_engine)
self.action_client.send_goal_async(goal)
  ↓
# 执行方 (action_executor) 边执行边报告进度
goal_handle.publish_feedback(feedback)
  ↓
# 最终返回结果
goal_handle.succeed()
```

项目里有两个核心 Action：`/execute_pose`（控制机械臂到目标位姿）和 `/action_executor/execute`（执行完整任务序列）。

### 你需要掌握的技能清单

- [ ] 能写一个 Node，带 Publisher 和 Subscriber
- [ ] 能写 Action Server 和 Action Client
- [ ] 理解 `callback_group` 以及什么时候用 `ReentrantCallbackGroup`
- [ ] 能写 launch 文件启动多节点
- [ ] 会用 `ros2 topic echo / list / info` 调试
- [ ] 理解 `colcon build --symlink-install` 和 `source install/setup.bash`

---

## 第②层：相机驱动——会用即可

### 用到的技术
- **Orbbec Gemini 2**（RGB-D 相机）
- **Orbbec SDK ROS 2 驱动**（C++，通过 git submodule 引入）
- 话题：`/camera/color/image_raw`, `/camera/depth/image_raw`, `/camera/depth/camera_info`

### 你需要知道的
- 启动命令：`ros2 launch orbbec_camera gemini2.launch.py`
- 深度图编码：`16UC1`（毫米）或 `32FC1`（米）
- 彩色图编码：`bgr8`
- 相机需配置 udev 规则
- 话题 remap 可以把默认话题名映射到 `/camera/color/...`

### 技能清单
- [ ] 能启动相机并确认话题有数据（`ros2 topic hz /camera/color/image_raw`）
- [ ] 理解 RGB 和深度图的分辨率对齐要求

---

## 第③层：VLM / AI——理解调用方式

### 用到的技术

| 技术 | 在这个项目中的作用 |
|------|-------------------|
| **OpenAI Python SDK** (`openai.OpenAI`) | 统一的 LLM 调用客户端 |
| **OpenAI 兼容 API 协议** | 本地 vLLM、阿里 DashScope、智谱都用同一套协议 |
| **Vision-Language Models** | Qwen-VL 系列（4B~235B）、GLM-4.5V |
| **Base64 图像编码** | 把 OpenCV 图像编码为 base64 字符串传给 LLM |
| **Prompt Engineering** | `MAGPIE_PROMPT` 约 300 行，定义输出格式 + 20 个 few-shot 示例 |
| **tiktoken** | 统计 token 数，控制上下文长度 |
| **python-dotenv** | 管理 API Key（TONGYI_API_KEY, ZHIPU_API_KEY） |
| **流式响应** (stream=True) | 实时打印 LLM 输出 |
| **vLLM** | 本地部署大模型推理服务 |
| **JSON 解析** | 从 LLM 输出的自由文本中提取 JSON |

### 你不需要做的
- 不需要自己训练模型——全部调用现成 API
- 不需要部署推理服务（除非你想切成本地 vLLM）

### 技能清单
- [ ] 会用 OpenAI Python SDK 发请求
- [ ] 理解 VLM 的输入格式（文本 + 图像 base64）
- [ ] 能看懂 prompt 并修改输出格式
- [ ] 能切换模型配置（改 `config.py`）
- [ ] 理解 API Key 的环境变量配置（`.env` 或 `export`）

---

## 第④层：视觉追踪——OpenCV 实战

### 用到的技术

| 技术 | 用途 |
|------|------|
| **OpenCV** (`cv2`) | 图像处理、追踪器创建、BBOX 绘制 |
| **cv2.TrackerCSRT** | 单目标追踪算法（Discriminative Correlation Filter） |
| **CvBridge** (`cv_bridge`) | ROS Image ↔ OpenCV numpy 互转 |
| **ZMQ** (`zmq`) | 与远程 PyTracking 服务的 REQ/REP 通信 |
| **Threading** | 追踪器管理（多物体并发） |
| **UUID** | 追踪会话唯一标识 |

### 你需要掌握的
- OpenCV 图像格式（BGR vs RGB，numpy array）
- CSRT 追踪器的工作方式：`tracker.init(frame, bbox)` → `tracker.update(frame)`
- ZMQ 基本用法：`zmq.Context()`, `socket.send_multipart()`, `socket.recv_json()`

### 技能清单
- [ ] 能用 OpenCV 读取/显示图像
- [ ] 能用 CvBridge 在 ROS 和 OpenCV 之间转换
- [ ] 理解单目标追踪器的工作方式
- [ ] 能看懂 ZMQ 通信代码

---

## 第⑤层：3D 位姿估计——核心算法层

### 用到的技术

| 技术 | 作用 |
|------|------|
| **相机内参** (fx, fy, cx, cy) | 从 `CameraInfo` 消息提取，用于反投影 |
| **深度图处理** (`numpy`) | 在 BBOX 中心 ROI 区域提取鲁棒深度（30% 分位数） |
| **针孔相机模型 / 反投影** | (u, v, depth) → (X, Y, Z) 相机坐标系 |
| **TF2** (`tf2_ros`) | 坐标变换：`camera_frame` → `base_link` |
| **message_filters** | 时间同步：对齐彩色图/深度图的时间戳 |
| **一阶低通滤波** | 平滑物体位置，减少抖动 |
| **手眼标定** | 确定相机在基座坐标系下的位置（静态 TF） |

### 反投影公式

```
X = (u - cx) * depth / fx
Y = (v - cy) * depth / fy
Z = depth
```

然后通过 TF 把 `(X_cam, Y_cam, Z_cam)` 转到 `(X_base, Y_base, Z_base)`。

### 技能清单
- [ ] 理解相机内参矩阵的含义（fx, fy, cx, cy）
- [ ] 理解针孔相机反投影公式
- [ ] 理解 TF 树（parent/child frame，静态 TF vs 动态 TF）
- [ ] 会用 `tf2_ros.Buffer.lookup_transform()` 查坐标变换
- [ ] 理解 `ApproximateTimeSynchronizer` 做多话题时间同步
- [ ] 了解深度图的噪声来源和分位数滤波的思路

---

## 第⑥层：夹爪控制——底层通信

### 用到的技术

| 技术 | 作用 |
|------|------|
| **Modbus RTU 协议** | 夹爪控制的核心协议 |
| **minimalmodbus** (Python 库) | Modbus 通信封装 |
| **pyserial** | 串口底层通信 |
| **CH340 USB 转串口** | 物理连接（USB ↔ RS-485） |

### Modbus 操作流程
```
1. write_register(0x0104, speed)     # 设速度
2. write_register(0x0105, force)     # 设力度
3. write_long(0x0102, position)      # 设目标位置
4. write_register(0x0108, 1)         # 触发运动
```

### 你不需要深入
- 夹爪控制在实际 Piper 链路里**不是主路径**——Piper 自带夹爪通过 CAN 控制
- ChangingTek 串口夹爪是 UR 场景的备选

### 技能清单
- [ ] 了解串口设备节点 (`/dev/ttyUSB0`) 和 udev 规则
- [ ] 了解 Modbus 的基本概念（从站地址、寄存器、功能码）
- [ ] 理解线程安全锁 (`threading.Lock()`) 为什么需要

---

## 第⑦层：机械臂控制——硬核但你不需精通

### Piper 方案

| 技术 | 作用 |
|------|------|
| **piper_sdk** (`C_PiperInterface_V2`) | CAN 总线通信 C++ 库的 Python 绑定 |
| **CAN 总线** | 上位机 ↔ 电机驱动器通信 |
| **SocketCAN** | Linux 下 CAN 接口驱动 (`can0`) |
| **四元数 / 欧拉角转换** (`scipy.spatial.transform`) | 姿态表示转换 |
| **单位换算** | 米 ↔ 0.001mm，弧度 ↔ 毫度 |

### UR Ruckig 方案

| 技术 | 作用 |
|------|------|
| **Ruckig 库** | 在线轨迹生成（Online Trajectory Generation） |
| **UR Robot Driver** (`ur_robot_driver`) | ROS 2 UR 驱动 |
| **MoveIt Servo** | 实时末端速度控制 |
| **forward_position_controller** | 前向位置控制器 |

### 两种方案对比

| | Piper | UR + Ruckig |
|------|-------|-------------|
| 谁做 IK | Piper SDK 内部 | UR 驱动/控制器 |
| 谁做轨迹规划 | Piper 固件 | Ruckig（你控制，参数可调） |
| 中途改目标 | 不支持 | 支持在线重规划 |
| 通信 | CAN 总线 | Ethernet + ROS 2 topics |

### 技能清单
- [ ] 理解 IK（逆运动学）的概念——"末端位姿 → 关节角度"
- [ ] 能区分笛卡尔空间控制和关节空间控制
- [ ] 理解 CAN 总线的基本概念（不是你要写 CAN 驱动，但要懂它是什么）
- [ ] 会配 `ip link set can0 type can bitrate 1000000`
- [ ] 理解四元数和欧拉角的区别，会用 `scipy` 互转
- [ ] 了解 Ruckig 的 OTG 概念（在线轨迹生成）

---

## 第⑧层：动作执行——把任务 JSON 变成真实运动

### 用到的技术

| 技术 | 作用 |
|------|------|
| **Python json** | 解析 VLM 返回的 JSON |
| **ROS 2 Action** | `/execute_pose` 客户端，发送目标位姿 |
| **TF2** | 查询末端当前位置、物体位姿 |
| **状态机** (while loop) | moveTo 的"远场追踪 → 近场锁定"状态切换 |
| **异步目标管理** | 非阻塞发送目标、取消、重发 |

### 核心逻辑
```
moveTo:
  远场：持续查物体位姿 → 发目标 → 偏移过大则取消重发
  近场：锁定最后位姿 → 发最终悬停位姿 → 结束

grip:
  张开 → 下探到物体Z-0.13m → 闭合 → 随机抬升

release:
  张开 → 抬升 → 回初始位姿
```

### 技能清单
- [ ] 能从非结构化 JSON 中正确解析字段
- [ ] 理解 Action 的异步调用模式（send_goal_async, get_result_async）
- [ ] 理解视觉伺服的"闭环"思想（一边动、一边看、一边调整）

---

## 第⑨层：仿真与可视化——调试必备

### 用到的技术

| 技术 | 作用 |
|------|------|
| **RViz2** | 显示机械臂模型、坐标系、物体位姿 |
| **URDF / Xacro** | 机械臂模型描述文件 |
| **TF 可视化** | 在 RViz 中查看 TF 树 |
| **Marker / MarkerArray** | 在 RViz 中画球、线框、文字标记 |
| **robot_state_publisher** | 把关节状态转成 TF |
| **Isaac Sim** | NVIDIA 的物理仿真平台（独立，未深度集成） |

### 调试流程
```bash
# 1. 在 RViz 中加载机械臂模型
ros2 launch piper_description display.launch.py

# 2. 查看 TF 树
ros2 run tf2_tools view_frames

# 3. 看标定结果
ros2 launch object_pose_pkg calibration_check.launch.py
```

### 技能清单
- [ ] 能启动 RViz2 并加载机械臂模型
- [ ] 能在 RViz 中查看 TF 变换关系
- [ ] 能看 URDF/Xacro 文件理解关节结构
- [ ] 会用 `ros2 run tf2_tools view_frames` 导出 TF 树

---

## 你应该优先学什么（按重要性排序）

```
必须会（项目跑起来的前提）：
  1. ROS 2 基础：Node / Topic / Service / Action / Launch
  2. colcon 编译和 source
  3. 会用 ros2 topic echo / service call / action send_goal 调试

需要理解（读懂代码的前提）：
  4. TF2 坐标变换
  5. OpenAI API 调用方式
  6. OpenCV 基础 + CvBridge
  7. Action 的异步调用模式

了解即可（改对应模块时再深看）：
  8. CAN 总线概念
  9. 相机内参和反投影
  10. IK 和轨迹规划原理
  11. Modbus RTU 协议
  12. ZMQ 通信模式
```

---

## 学习路径建议

```
第 1-2 天：ROS 2 基础
  → 写一个 Node，带 Pub/Sub
  → 写一个 Service 的 Server/Client
  → 写一个 Action 的 Server/Client
  → 写一个 launch 文件

第 3 天：读Magpie代码
  → 从 action_executor_pkg 开始（最接近业务逻辑）
  → 再看 vlm_engine_pkg（理解 VLM 调用流程）
  → 再看 object_pose_pkg（理解位置估计）

第 4 天：跑起来
  → 先仿真（sim_piper_node + RViz）
  → 再真机（调低速度！）

第 5 天后：按需深入
  → 要改追踪 → 深入 tracking_pkg + OpenCV
  → 要改位姿 → 深入 TF2 + 相机内参
  → 要换机械臂 → 深入 piper_sdk 或 ruckig
```
