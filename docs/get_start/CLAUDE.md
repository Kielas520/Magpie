# Magpie (Magpie) — VLM + Tracking + Manipulation 工作空间

基于 ROS 2 Humble 的视觉-语言-操作一体化机器人系统，使用 Qwen-VL 多模态大模型理解自然语言指令，通过 CSRT 跟踪 + 深度投影获取物体 3D 位姿，控制 **Piper 机械臂**（通过 piper_sdk CAN 接口）执行抓取任务。

## 项目结构

```
src/
├── magpie_interfaces/      # 自定义 ROS 2 消息/服务/动作定义
├── vlm_engine_pkg/        # VLM 推理节点 (Qwen-VL, 通义千问/智谱)
├── voice_command_pkg/     # 语音指令节点 (ASR 占位, 调用 /vlm/task_command)
├── tracking_pkg/          # 视觉跟踪节点 (CSRT 本地跟踪 / ZMQ 远程跟踪)
├── object_pose_pkg/       # 2D跟踪→3D位姿 (深度投影 + TF变换 + 平滑滤波)
├── foundationpose_pkg/    # FoundationPose 6-DoF 位姿估计 (ZMQ 远程客户端)
├── action_executor_pkg/   # 动作执行引擎 (解析 VLM JSON → moveTo/grip/release)
├── piper_control_pkg/     # Piper 真机控制 (CAN总线, /execute_pose ActionServer)
├── gripper_pkg/           # 串口夹爪控制 (ChangingTek, Float64话题)
├── moveit_ur_pkg/         # [旧] UR 机械臂 MoveIt 控制 (已迁移至 piper_control_pkg)
├── ruckig_pkg/            # [旧] 在线轨迹生成 (已迁移至 piper 原生运动)
├── isaac_sim_adapter_pkg/ # Isaac Sim 仿真适配
├── robotiq_description/   # Robotiq 夹爪 URDF
└── camera_driver_pkg/     # Orbbec 相机 ROS2 驱动
```

## 核心数据流

```
语音/文本指令 → VlmRobotNode → LLM返回JSON {acts, objs}
                                   │
              ┌────────────────────┼────────────────────┐
              ▼                    ▼                    ▼
     /vlm/task_command     /tracking/start      /action_executor/execute
     (service 返回结果)     (启动视觉跟踪)       (ActionServer 执行动作序列)
                                                        │
                          ┌─────────────────────────────┤
                          ▼                             ▼
              ObjectPoseNode                   PiperControlNode
          (2D bbox→3D 位姿,                   (/execute_pose action
           TF base_link→物体名)                 → piper_sdk CAN → 机械臂)
                          │                             │
                          ▼                             ▼
              /object_pose/target               /gripper (Bool话题)
              (ObjectPoseArray)                 (True=闭合, False=张开)
```

## 关键 ROS 接口

| 接口 | 类型 | 说明 |
|------|------|------|
| `/vlm/task_command` | Service (VlmCommand) | 发送自然语言指令，返回 JSON 识别结果 |
| `/tracking/start` | Service (StartTracking) | 传入图像+bboxes，启动多对象 CSRT 跟踪 |
| `/tracking/stop` | Service (StopTracking) | 停止跟踪 |
| `/tracking/result` | Topic (TrackingResult) | 实时发布跟踪 bbox |
| `/object_pose/target` | Topic (ObjectPoseArray) | 发布物体在 base_link 下的 3D 位姿 |
| `/action_executor/execute` | Action (ExecuteTaskSequence) | 接收 VLM JSON，执行任务序列 |
| `/execute_pose` | Action (ExecutePose) | 末端位姿控制（PiperControlNode 提供） |
| `/gripper` | Topic (Bool) | 夹爪控制 (True=闭合, False=张开) |
| `/go_home` | Service (Trigger) | 机械臂回零（PiperControlNode 提供） |
| `/preset_pose` | Topic (String) | 预设位姿指令（如 "grasp_pose"） |

## VLM JSON 协议

VLM 返回的 JSON 格式：
```json
{
  "say": "好的，我看到了红色水杯",
  "task": "抓取红色水杯",
  "acts": [["moveTo", "red_cup"], ["grip", "red_cup"], ["release"]],
  "objs": {"red_cup": [248, 497, 383, 912]}
}
```
- `acts`: 动作序列，支持 `moveTo`(移动到物体上方)/`grip`(下探+抓取)/`release`(松开+回初始位姿)
- `objs`: 物体名→归一化 bbox [x1,y1,x2,y2]，坐标范围 0-1000

## 动作执行逻辑 (action_executor_pkg)

1. **moveTo**: 远场持续视觉跟踪(动态重规划) → 近场锁定最后位姿 → 计算 hover 位姿(物体上方+偏移) → 调用 /execute_pose
2. **grip**: 读取锁定的物体位姿 → 张开夹爪 → 下探到物体 z-0.13m(电子围栏≥0.14m) → 闭合夹爪 → 随机上抬 0.05-0.1m
3. **release**: 张开夹爪 → 随机上抬 → 回到预设初始位姿(硬编码)

## Piper 控制节点 (piper_control_pkg/piper_control_node.py)

- 使用 `piper_sdk.C_PiperInterface_V2` 通过 CAN 总线控制真实 Piper 机械臂
- 启动时 `auto_enable=true`(默认): 自动使能 → 回零(所有关节归 0)
- 运动模式: MOVE_P(0)/MOVE_J(1)/MOVE_L(2)，默认 MOVE_P
- 末端位姿采用 scipy `Rotation.as_euler('xyz')` 转欧拉角
- 夹爪控制通过 `/gripper` Bool 话题映射到 `GripperCtrl`
- 定时发布 TF(base_link→right_arm_flange_link) 和 joint_states
- 支持示教模式自动恢复：检测到退出示教后自动切回 CAN 控制
- 销毁时先回零(3s超时)再 disable 再断开 CAN

仿真节点 `sim_piper_node.py`: 纯 Python IK(阻尼最小二乘法)+URDF解析，在RViz中可视化运动

## 位姿管道 (object_pose_pkg)

1. tracking bbox 中心 + 深度 ROI(默认shrink=0.4) → 相机坐标系 (X,Y,Z)
2. TF 变换 camera_frame → base_link
3. 一阶低通滤波 (alpha=0.3)
4. 发布 ObjectPoseArray + TF(物体名)
5. 超时剔除 (pose_cache_timeout=0.5s)

## 模型配置 (vlm_engine_pkg)

- 支持 Qwen3-VL 系列 (4B/8B/30B/235B)、GLM-4.5V 等，通过 OpenAI 兼容 API 调用
- 本地模型通过 vLLM 部署 (如 `http://192.168.10.242:12067/v1`)
- 云端模型通过 DashScope/智谱 API
- API Key 通过 `.env` 文件配置 (`TONGYI_API_KEY`, `ZHIPU_API_KEY`)

## 启动方式

全流程启动 (真机):
```bash
source /home/tsingtech/piper_ros/install/setup.bash
source /home/tsingtech/Azure_Kinect_ROS_Driver/install/setup.bash
source install/setup.bash
ros2 launch object_pose_pkg full_pipeline.launch.py
```

单独启动 Piper 控制:
```bash
ros2 launch piper_control_pkg piper_control.launch.py auto_enable:=true move_speed_rate:=20
```

## 分支说明

当前在 `feature/q5-dual-arm` 分支，为适配星动纪元 Q5 双臂机器人做了迁移开发。Piper 控制包替代了原来的 UR(ruckig+moveit) 方案。
