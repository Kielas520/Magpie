# GraspNet Baseline

基于 [GraspNet-1Billion](https://openaccess.thecvf.com/content_CVPR_2020/papers/Fang_GraspNet-1Billion_A_Large-Scale_Benchmark_for_General_Object_Grasping_CVPR_2020_paper.pdf) (CVPR 2020) 的抓取检测推理与实机部署工程。

---

## 文档导航

| 文档 | 用途 |
|------|------|
| [doc/QUICKSTART.md](doc/QUICKSTART.md) | 环境搭建 + 最快跑通一个 demo |
| [doc/DEMOS.md](doc/DEMOS.md) | 所有 demo 脚本说明与启动命令 |
| [doc/ARCHITECTURE.md](doc/ARCHITECTURE.md) | 代码架构、数据流、论文-代码对照 |
| [doc/DEPLOYMENT.md](doc/DEPLOYMENT.md) | 完整部署流程：数据集、相机、手眼标定、排障 |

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

## 论文引用

```
@inproceedings{fang2020graspnet,
  title={GraspNet-1Billion: A Large-Scale Benchmark for General Object Grasping},
  author={Fang, Hao-Shu and Wang, Chenxi and Gou, Minghao and Lu, Cewu},
  booktitle={CVPR},
  year={2020}
}
```
