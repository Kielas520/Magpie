# GraspNet Baseline

基于 [GraspNet-1Billion](https://openaccess.thecvf.com/content_CVPR_2020/papers/Fang_GraspNet-1Billion_A_Large-Scale_Benchmark_for_General_Object_Grasping_CVPR_2020_paper.pdf) (CVPR 2020) 的抓取检测推理与实机部署工程。

本项目作为 **graspnet_pkg** ROS 2 节点集成到 Magpie 全管线中，通过订阅 `/camera/color/image_raw`、`/camera/depth/image_raw` 和 `/camera/depth/camera_info` 接收数据，发布 `GraspCandidateArray` 到 `/graspnet/grasps`，并提供 `/graspnet/detect` 按需服务，与其他 pkg 保持统一的数据接口风格。

所有源码（模型、工具、脚本、文档）已迁移至 `graspnet_pkg/graspnet_pkg/` 目录下，原 `src/graspnet/` 已删除。

---

## 文档导航

| 文档 | 用途 |
|------|------|
| [doc/QUICKSTART.md](doc/QUICKSTART.md) | 环境搭建 + 最快跑通一个 demo |
| [doc/DEMOS.md](doc/DEMOS.md) | 所有 demo 脚本说明与启动命令 |
| [doc/ARCHITECTURE.md](doc/ARCHITECTURE.md) | 代码架构、数据流、论文-代码对照 |
| [doc/DEPLOYMENT.md](doc/DEPLOYMENT.md) | 完整部署流程：数据集、相机、手眼标定、排障 |

---

## ROS2 接口

### 订阅（数据接收）

| Topic | 类型 | 说明 |
|-------|------|------|
| `/camera/color/image_raw` | `sensor_msgs/Image` | 彩色图像（BGR8） |
| `/camera/depth/image_raw` | `sensor_msgs/Image` | 深度图像（16UC1 / 32FC1） |
| `/camera/depth/camera_info` | `sensor_msgs/CameraInfo` | 相机内参 |

### 发布（数据输出）

| Topic | 类型 | 说明 |
|-------|------|------|
| `/graspnet/grasps` | `magpie_interfaces/GraspCandidateArray` | 抓取候选列表（按得分降序） |
| `/graspnet/debug_image` | `sensor_msgs/Image` | 调试可视化图（可选，需开启参数） |

### 服务

| Service | 类型 | 说明 |
|---------|------|------|
| `/graspnet/detect` | `magpie_interfaces/DetectGrasps` | 按需触发一次抓取检测，返回 `GraspCandidateArray` |

### GraspCandidate 消息定义

```
std_msgs/Header header
geometry_msgs/Pose pose         # 抓取位姿
float32 score                   # 得分 (0~1)
float32 width                   # 夹爪开合宽度 (m)
float32 height                  # 夹爪高度 (m)
float32 depth                   # 夹爪深度 (m)
int32 object_id                 # 物体 ID
```

---

## 目录结构

```
├── run/                    # 运行脚本（demo + command）
│   ├── demo.py             # 离线示例图片推理
│   ├── demo_kinect_azure.py        # Kinect 单帧推理
│   ├── demo_kinect_multi_object.py # Kinect 多物体聚类
│   ├── demo_realsense_d435.py      # RealSense D435 单帧推理
│   ├── demo_realtime.py            # 实时连续推理（2D+3D）
│   └── command_*.sh                # 各脚本一键启动
├── models/                 # 网络模型
├── utils/                  # 工具函数
├── dataset/                # 数据集加载
├── pointnet2/ knn/         # CUDA 扩展
├── graspnetAPI/            # GraspNet API
├── tools/                  # 辅助工具
├── scripts/                # 环境/部署脚本
├── doc/                    # 文档
├── train.py                # 训练入口
└── test.py                 # 批量测试入口
```

ROS 2 封装层（`graspnet_node.py`、参数配置、launch 文件）位于上级 `graspnet_pkg/` 目录。

---

## 最快启动

> **所有脚本/工具必须在 `graspnet-baseline` conda 环境下运行**。  
> 一键脚本会自动激活，手动运行前请先 `conda activate graspnet-baseline`。

```bash
# 1. 配环境（首次）
bash setup_env.sh

# 2. 跑 Kinect 单帧 demo
bash run/command_demo_kinect_live.sh

# 3. 跑实时推理 demo（2D + 3D 同步显示）
bash run/command_demo_realtime.sh
```

### ROS2 节点启动

```bash
# 单独启动 graspnet 节点
ros2 launch graspnet_pkg graspnet.launch.py

# 或在全管线中自动启动（已集成在 full_pipeline_ur5.launch.py）
ros2 launch magpie_bringup full_pipeline_ur5.launch.py
```

### 参数配置

编辑 `graspnet_pkg/config/graspnet.yaml`：

```yaml
/graspnet_node:
  ros__parameters:
    checkpoint_path: "/path/to/checkpoint-kn.tar"  # 必填
    num_point: 20000
    num_view: 300
    collision_thresh: 0.0
    topk: 10
    base_frame: "base_link"
    camera_frame: "camera_base"
    publish_debug_image: false
    inference_every_n_frames: 1
```

---

## 脚本速查

| 脚本 | 功能 |
|------|------|
| `run/command_demo_kinect_live.sh` | Kinect 单帧推理 |
| `run/command_demo_kinect_multi.sh` | Kinect 多物体聚类 |
| `run/command_demo_realtime.sh` | 实时连续推理（2D+3D） |
| `run/command_demo.sh` | 离线示例图片推理 |
| `run/command_train.sh` | 训练 |
| `run/command_test.sh` | 批量测试 + AP 评估 |
| `run/command_vis_dump.sh` | 可视化 dump 结果 |

---

## 依赖

- Python 3.10 / PyTorch 2.x + CUDA 12.1
- Open3D >= 0.8 / NumPy / SciPy / OpenCV
- Azure Kinect SDK + pyk4a 或 RealSense SDK + pyrealsense2
- [graspnetAPI](https://github.com/graspnet/graspnetAPI)
- ROS 2 Humble / rclpy / sensor_msgs / cv_bridge / tf2_ros

## 论文引用

```
@inproceedings{fang2020graspnet,
  title={GraspNet-1Billion: A Large-Scale Benchmark for General Object Grasping},
  author={Fang, Hao-Shu and Wang, Chenxi and Gou, Minghao and Lu, Cewu},
  booktitle={CVPR},
  year={2020}
}
```
