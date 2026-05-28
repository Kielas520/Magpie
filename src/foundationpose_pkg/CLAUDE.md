# foundationpose_pkg — FoundationPose 6-DoF 远程推理客户端

通过 ZMQ 协议调用远程 FoundationPose 服务端，实现基于 RGB-D 的物体 6-DoF 位姿估计。将推理结果发布为 ROS 2 PoseStamped 消息和 TF 变换。

## 架构

```
┌────────────────────────────────────────────────────────────┐
│                   foundationpose_pkg                       │
│                                                            │
│  ┌─────────────────────┐    ZMQ REQ/REP    ┌────────────┐  │
│  │ foundation_pose_node │ ◄──────────────► │ 远程 GPU   │   │
│  │                     │   multipart JSON  │ 服务端     │   │
│  │  RemoteFoundation   │   + 图像数据      │ (Python)   │   │
│  │  PoseClient         │                   │ Foundation │  │
│  └─────────────────────┘                   │ Pose 模型   │   │
│           │                                 └────────────┘ │
│           ▼                                               │
│  /foundation_pose/pose (PoseStamped)                      │
│  TF: camera_link → foundation_pose_object                 │
└────────────────────────────────────────────────────────────┘
```

## 文件结构

```
foundationpose_pkg/
├── foundationpose_pkg/
│   ├── __init__.py                          # 空
│   ├── foundation_pose_node.py             # ROS2 节点：订阅 RGB-D → 调用远程推理 → 发布位姿
│   └── remote_foundation_pose_client.py    # ZMQ 客户端库：init/update/release 协议
├── wsh_fdt_client/
│   ├── remote_client.py                    # [重复] 与 remote_foundation_pose_client.py 完全相同的代码
│   └── run_client.py                       # 独立脚本：直接读取 Orbbec 相机 + 远程推理 + cv2 可视化
├── launch/
│   └── foundation_pose.launch.py           # Launch 文件
├── meshes/                                 # 放置 .obj 网格文件（当前为空，仅 .gitkeep）
├── package.xml
└── setup.py
```

## 数据流详解

### 节点: foundation_pose_node

**输入话题：**
| 话题 | 类型 | 说明 |
|------|------|------|
| `/camera/color/image_raw` | Image | 彩色图像 (BGR8) |
| `/camera/depth/image_raw` | Image | 深度图像 (16UC1 或 32FC1) |
| `/camera/color/camera_info` | CameraInfo | 相机内参 K |

彩色和深度通过 `ApproximateTimeSynchronizer`(slop=0.05s) 进行时间同步。

**输出：**
| 接口 | 类型 | 说明 |
|------|------|------|
| `/foundation_pose/pose` | PoseStamped | 物体 6-DoF 位姿，frame_id=camera_link |
| TF `camera_link` → `foundation_pose_object` | TransformStamped | 可选（publish_tf=true），用于可视化 |

**运行流程：**

1. **节点启动** → 连接 ZMQ 服务端，生成 session_id (UUID)
2. **等待 CameraInfo** → 缓存内参矩阵 K (3×3)
3. **首次 RGB-D 同步帧到达** → `_do_init()`:
   - 向服务端发送 init 请求（text_prompt + cam_K + mesh 文件 + 首帧 color/depth）
   - 服务端返回 init_pose 和 bbox_corners
   - `self._init_done = True`
4. **后续每帧** → `_do_update()`:
   - 将 color (JPEG 编码, quality=80) + depth (uint16 raw) 通过 ZMQ multipart 发送
   - 服务端返回 16 元素 pose 数组（4×4 齐次变换矩阵展平）
   - `pose16_to_msg()` 将 4×4 矩阵转为 PoseStamped（rotation matrix → quaternion）
   - 发布 `/foundation_pose/pose`
5. **节点销毁** → 发送 release 命令给服务端释放资源，关闭 ZMQ socket

### ZMQ 协议 (RemoteFoundationPoseClient)

**传输层：** ZMQ REQ/REP，请求-响应模式，接收超时默认 5s

**三种命令：**

#### init — 初始化跟踪器
```
发送: multipart [meta_json, mesh_bytes, color_bytes, depth_bytes]
  meta_json = {
    "cmd": "init",
    "session_id": "<uuid>",
    "width": 1280, "height": 720,
    "text_prompt": "a red cup",
    "cam_K": [[fx,0,cx],[0,fy,cy],[0,0,1]]
  }

响应: {"status": "ok", "pose": [...16 floats], "bbox": [...8 corners]}
  或: {"status": "error", "msg": "..."}
```

#### update — 逐帧更新追踪
```
发送: multipart [meta_json, color_bytes, depth_bytes]
  meta_json = {"cmd": "update", "session_id": "<uuid>", "width": 1280, "height": 720}

响应: {"status": "ok", "pose": [...16 elements of 4x4 matrix]}
  或: {"status": "error", "msg": "..."}
```

#### release — 释放会话资源
```
发送: {"cmd": "release", "session_id": "<uuid>"}
响应: {"status": "ok"} 或 {"status": "error", "msg": "..."}
```

**编码格式：**
- 彩色图：JPEG 编码 (cv2.imencode, quality=80)
- 深度图：uint16 raw bytes（32FC1 需先×depth_scale_to_mm 转 uint16）
- Mesh 文件：原始字节流

## 关键参数

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `zmq_server` | `tcp://127.0.0.1:5555` | ZMQ 服务端地址 |
| `zmq_timeout_ms` | 5000 | ZMQ 超时 |
| `text_prompt` | `""` | 物体描述文本（必填才能 init） |
| `mesh_path` | `""` | 物体 .obj 网格路径（相对 meshes/ 或绝对路径） |
| `depth_scale_to_mm` | 1000.0 | 32FC1 转 uint16 的缩放系数 |
| `max_update_rate_hz` | 0.0 (不限) | 最大推理频率限制 |
| `publish_tf` | false | 是否发布物体 TF |
| `pose_frame_id` | `camera_link` | 输出位姿的 frame_id |
| `object_frame_id` | `foundation_pose_object` | 物体 TF child frame |

## 启动方式

```bash
ros2 launch foundationpose_pkg foundation_pose.launch.py \
    zmq_server:="tcp://192.168.1.100:5555" \
    text_prompt:="a red cup on the table" \
    mesh_path:="red_cup.obj"
```

## 与 object_pose_pkg 的关系

当前 `object_pose_node.py` 使用简单的 **深度投影法**（tracking bbox 中心 + 深度值 → 3D），只输出物体中心位置，不输出姿态（orientation 固定为单位四元数）。

`foundation_pose_node` 输出完整 **6-DoF 位姿**（位置+朝向），精度和稳定性更高。规划中（object_pose_node.py:219 的 TODO）将用 FoundationPose 替换当前的深度投影方案。

两者的输入话题（RGB-D 话题名）兼容，可以平行运行用于对比测试。

## 已知问题

1. **代码重复**：`remote_foundation_pose_client.py` 与 `wsh_fdt_client/remote_client.py` 包含完全相同的 `RemoteFoundationPoseClient` 类，应合并为单一源文件
2. **无测试**：package.xml 声明了 pytest 测试依赖但无实际测试文件
3. **meshes 目录为空**：需要手动放置目标物体的 .obj 文件
4. **无重连机制**：ZMQ 连接断开后不会自动重连，需要重启节点
5. **深度编码容错有限**：不支持的深度编码直接 raise ValueError，没有降级策略
6. **独立脚本依赖缺失**：`wsh_fdt_client/run_client.py` 依赖的 `logger`、`rgbd_cam`、`vis`、`looptick` 模块不在本包中，无法独立运行
