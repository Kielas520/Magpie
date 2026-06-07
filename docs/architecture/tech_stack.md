# 技术栈全景图

> 读完本文，你会知道每项技术在哪一层用到、需要掌握到什么深度。

## 九层技术栈

```
┌─ ⑨ 仿真与可视化   │ Isaac Sim, URDF/Xacro, RViz2            │ 了解即可
├─ ⑧ 动作执行       │ ROS2 Action, JSON, 状态机                │ 会用
├─ ⑦ 机械臂控制     │ UR RTDE / Piper SDK / CAN / IK/FK       │ 了解原理
├─ ⑥ 夹爪控制       │ Modbus RTU, 串口通信                     │ 了解
├─ ⑤ 3D 位姿估计    │ TF2, 相机内参, 反投影, 卡尔曼滤波        │ 理解核心算法
├─ ④ 视觉追踪       │ OpenCV (CSRT), ZMQ, 多线程               │ 会用
├─ ③ VLM / AI 层    │ OpenAI API, LLM, Prompt Engineering      │ 理解调用方式
├─ ② 相机驱动层     │ Azure Kinect ROS2 驱动                   │ 会用
├─ ① ROS 2 基础层   │ rclpy, colcon, launch, QoS               │ 必须熟练掌握
└────────────────────┴─────────────────────────────────────────┘
```

## 第①层: ROS 2 基础 (必须熟练掌握)

| 概念 | 用途 |
|------|------|
| Node, Publisher/Subscriber | 所有包的基础通信 |
| Service (Server + Client) | VLM 指令、追踪启动/停止 |
| Action (Server + Client) | `/execute_pose`、`/action_executor/execute` |
| 参数系统 (declare/get) | 所有节点配置 |
| Launch 文件 (Python) | 全流程启动 |
| QoS 配置 | 深度图、追踪结果 |
| MultiThreadedExecutor | 并发处理回调 (vlm_engine, piper, action_executor) |
| ReentrantCallbackGroup | Action/Service 可重入 |
| colcon build | 编译 (`--symlink-install`) |

### Action 是最重要的 ROS 2 概念

Action = 带反馈和结果的长时间任务:

```python
self.action_client.send_goal_async(goal)
  → 执行方边执行边 publish_feedback(feedback)
  → 最终 goal_handle.succeed() 或 abort()
```

### 技能清单

- [ ] 能写 Node 带 Pub/Sub
- [ ] 能写 Action Server 和 Client
- [ ] 理解 callback_group 和 ReentrantCallbackGroup
- [ ] 能写 launch 文件启动多节点
- [ ] 会用 `ros2 topic echo/list/info` 调试
- [ ] 理解 `colcon build --symlink-install` 和 `source install/setup.bash`

## 第②层: 相机驱动 (会用)

- **Azure Kinect DK** (RGB-D, ToF 深度)
- 话题: `/camera/color/image_raw`, `/camera/depth/image_raw`, `/camera/depth/camera_info`
- 深度编码: `32FC1` (米), 彩色编码: `bgra`
- 需配置 udev 规则

## 第③层: VLM / AI (理解调用方式)

| 技术 | 作用 |
|------|------|
| OpenAI Python SDK | 统一 LLM 调用客户端 |
| OpenAI 兼容 API | 本地 vLLM / 阿里 DashScope / 智谱 同一套协议 |
| Vision-Language Models | Qwen3-VL (4B-235B)、GLM-4.5V |
| Base64 图像编码 | OpenCV 图像 → base64 → LLM |
| Prompt Engineering | `MAGPIE_PROMPT` (~300 行, 20 个 few-shot 示例) |
| tiktoken | 统计 token 数 |
| python-dotenv | 管理 API Key |
| vLLM | 本地推理服务部署 |
| JSON 解析 | 从 LLM 自由文本输出中提取 JSON |

**不需要**自己训练模型，全部调用现成 API。

## 第④层: 视觉追踪 (OpenCV 实战)

| 技术 | 用途 |
|------|------|
| OpenCV (`cv2.TrackerCSRT`) | 单目标追踪 |
| CvBridge (`cv_bridge`) | ROS Image ↔ OpenCV numpy 互转 |
| ZMQ (`zmq`) | 远程 PyTracking REQ/REP 通信 |
| Threading + UUID | 多物体并发追踪 |

核心流程: `tracker.init(frame, bbox)` → 每帧 `tracker.update(frame)` → 发布 bbox

## 第④.⑤层: 抓取检测 (GraspNet)

| 技术 | 作用 |
|------|------|
| PointNet2 (CUDA) | 点云特征提取（采样、分组、插值） |
| PyTorch + torchvision | 深度学习框架与视觉库 |
| Open3D | 点云预处理与可视化 |
| graspnetAPI | 6-DoF/矩形抓取表示、NMS 过滤、DexNet 质量评估 |
| grasp-nms | GPU 加速非极大值抑制 |
| autolab-core/perception | Berkeley 抓取分析工具链（RigidTransform, SDF 等） |
| trimesh | 三角网格碰撞检测 |
| scikit-image/learn | 图像 PCA 降噪 |

核心流程: RGB-D → PointNet2 推理 → grasp candidates → NMS 排序 → Pose 输出

## 第⑤层: 3D 位姿估计 (核心算法)

| 技术 | 作用 |
|------|------|
| 相机内参 (fx,fy,cx,cy) | 反投影计算 |
| 深度图分位数滤波 | BBOX 底部 1/3 区域取可配置分位数 (默认 10%)，取物体前表面 |
| 反投影公式 | `X=(u-cx)*Z/fx, Y=(v-cy)*Z/fy, Z=depth` |
| TF2 (`tf2_ros`) | `camera_base` → `base_link` 坐标变换 |
| 卡尔曼滤波 | 位姿平滑预测 |
| 手眼标定 | 静态 TF: `base_link` → `camera_base` |

## 第⑥层: 夹爪控制 (底层通信)

| 技术 | 作用 |
|------|------|
| Modbus RTU 协议 | Robotiq 2F-140 控制协议 |
| pyserial / minimalmodbus | 串口通信 |
| RS-485 (CH340) | 物理连接 |

流程: `write register(速度/力/位置) → write register(触发) → read register(状态回读)`

Piper 内置夹爪通过 CAN 控制，不走此路径。

## 第⑦层: 机械臂控制 (了解原理)

### UR5 (RTDE) 方案

```
/execute_pose → ur_rtde_controller → moveL() → TCP:30004 → UR5 内置 IK
```

### Piper 方案

```
/execute_pose → piper_control_node → EndPoseCtrl() → piper_sdk (内部 IK) → CAN
```

| | UR5 RTDE | Piper |
|------|------|------|
| IK 位置 | UR5 控制器内置 | piper_sdk C++ 库内部 |
| 轨迹规划 | UR5 梯形 profile | Piper 固件 |
| 通信 | Ethernet TCP:30004 | CAN 总线 |
| 中途改目标 | stopL + 重新 moveL | 取消 + 重新 EndPoseCtrl |

### 单位换算

| 量 | ROS 2 (SI) | Piper SDK | 换算 |
|----|-----------|-----------|------|
| 位置 | 米 (m) | 0.001mm | ×1,000,000 |
| 角度 | 弧度 (rad) | 毫度 | ×180,000/π |

## 第⑧层: 动作执行 (状态机)

核心: 解析 VLM JSON → 按序执行 `[moveTo, grip, release]`

```
moveTo: 远场视觉伺服(动态重规划) → 近场锁定 → 悬停
grip:   张开 → 下探(电子围栏) → 闭合 → 抬升
release: 张开 → 抬升
```

## 第⑨层: 仿真与可视化

| 技术 | 作用 |
|------|------|
| RViz2 | 显示机械臂模型、TF、Marker |
| URDF/Xacro | 机械臂模型描述 |
| robot_state_publisher | 关节状态 → TF |
| Isaac Sim | NVIDIA 物理仿真 |

## 学习优先级

```
必须会 (前置):
  1. ROS 2: Node/Topic/Service/Action/Launch
  2. colcon 编译和 source
  3. ros2 topic echo / service call / action send_goal 调试

需要理解 (读代码):
  4. TF2 坐标变换
  5. OpenAI API 调用方式
  6. OpenCV + CvBridge
  7. Action 异步调用模式

了解即可 (改对应模块时深看):
  8. CAN 总线概念
  9. 相机内参和反投影
  10. IK 和轨迹规划
  11. Modbus RTU
  12. ZMQ
```
