# 代码架构与数据流

本文档说明 GraspNet Baseline 的代码结构、数据流向以及论文概念与代码的对应关系。

---

## 快速验证

```bash
# 导入自检
python -c "import torch, pointnet2._ext, knn_pytorch.knn_pytorch; from graspnetAPI import GraspGroup; print('OK')"

# 语法验证
python -m py_compile run/demo_realtime.py
python -m py_compile run/demo_kinect_azure.py
```

---

## 整体数据流

```
相机/图片 → 深度→点云 → ROI过滤 → 固定点数采样 → GraspNet 推理 → 抓取候选解码 → 碰撞过滤 → 输出
```

### 模块对应

```
点云 (相机坐标) ──► PointNet++ Backbone ──► 种子点 fp2_xyz
                             │
                             ▼
                    ApproachNet (objectness + view)
                             │
                             ▼
             CloudCrop (圆柱对齐多档深度) ► OperationNet + ToleranceNet
                             │
                             ▼
                        pred_decode ──► 17维抓取 ──► GraspGroup / 碰撞过滤
```

---

## 目录结构

```
graspnet-baseline/
├── run/                          # 运行脚本
│   ├── demo.py                   # 离线示例推理
│   ├── demo_realtime.py          # 实时推理（2D+3D）
│   ├── demo_kinect_azure.py      # Kinect 单帧
│   ├── demo_kinect_multi_object.py  # Kinect 多物体
│   ├── demo_realsense_d435.py    # RealSense 单帧
│   └── command_*.sh              # 一键启动脚本
├── models/              # 网络模型
│   ├── graspnet.py      # GraspNet 主网络 + pred_decode
│   ├── backbone.py      # PointNet++ 主干
│   ├── modules.py       # ApproachNet, CloudCrop, OperationNet, ToleranceNet
│   └── loss.py          # 训练损失
├── pointnet2/           # PointNet++ CUDA 扩展
├── knn/                 # KNN CUDA 扩展
├── utils/               # 工具函数
│   ├── data_utils.py    # CameraInfo, 深度转点云, 工作区掩码
│   ├── loss_utils.py    # 旋转矩阵生成, 抓取视角采样
│   └── collision_detector.py  # 无模型碰撞检测
├── dataset/             # 数据集加载
│   └── graspnet_dataset.py
├── graspnetAPI/         # GraspNet API（数据结构 + 可视化）
│   └── graspnetAPI/
│       ├── grasp.py     # Grasp, GraspGroup, RectGrasp
│       └── utils/       # 3D 夹爪渲染, 坐标变换
├── tools/               # 辅助工具（ROI 选择, 可视化 dump）
├── scripts/             # 环境/部署脚本
├── doc/                 # 文档
├── train.py             # 训练入口
└── test.py              # 批量测试入口
```

---

## 核心函数详解

### 模型加载

```python
net = GraspNet(input_feature_dim=0, num_view=300, num_angle=12, num_depth=4,
               cylinder_radius=0.05, hmin=-0.02,
               hmax_list=[0.01, 0.02, 0.03, 0.04], is_training=False)
# input_feature_dim=0 表示仅使用 xyz 坐标，不使用额外特征
# num_view=300：在球面上采样 300 个候选接近方向
# num_angle=12：平面内转角离散为 12 档（每档 π/12）
# num_depth=4：4 档抓取深度 [0.01, 0.02, 0.03, 0.04]m
```

### 深度转点云

`utils/data_utils.py` → `create_point_cloud_from_depth_image()`  
针孔模型反投影：对每个像素 (u,v)，z = depth / scale，x = (u-cx)·z/fx，y = (v-cy)·z/fy。

### 推理流程

1. `to_end_points()` — 深度→点云→ROI掩码→采样20000点→Open3D点云+网络输入字典
2. `infer_grasp()` — 前向推理 + `pred_decode()` 解码
3. 碰撞过滤（可选） — `ModelFreeCollisionDetector` 体素法
4. NMS + 按分数排序 + Top-K 截断
5. 可视化：`Grasp.to_open3d_geometry()` (3D) / `project_grasps_to_2d()` (2D)

### GraspGroup 数据格式

每条抓取为 17 维向量：
```
[score, width, height, depth, R(9), translation(3), object_id]
```

---

## 论文概念 ↔ 代码对照

| 论文概念 | 代码实现 | 位置 |
|----------|----------|------|
| 场景点云 | `end_points['point_clouds']` | 输入 |
| 种子点 | `fp2_xyz`（1024 点） | `models/backbone.py` |
| 接近方向 | `grasp_top_view_xyz`（300 模板取最大） | `ApproachNet` |
| 圆柱邻域 | `CloudCrop` → `vp_features` | `models/modules.py` |
| 平面内转角 | `grasp_angle`（12 类 argmax） | `OperationNet` |
| 抓取深度 | `grasp_depth`（4 档 argmax） | `pred_decode` |
| 最终分数 | `grasp_score × tolerance / GRASP_MAX_TOLERANCE` | `pred_decode` |
| 抓取帧 | `batch_viewpoint_params_to_matrix(approaching, angle)` | `utils/loss_utils.py` |

---

## 关键注意事项

1. **`cloud_o3d` 和 `end_points` 不是一回事**：前者给 Open3D 显示，后者给网络推理。
2. **坐标系**：推理输出在相机坐标系下；上机械臂需手眼标定后做坐标变换。
3. **score 不是执行概率**：它仅用于候选排序，真实执行还需 IK、路径规划、碰撞检测。
4. **ROI 是图像区域**：不是 3D 工作空间，用于抑制边缘噪声。
5. **种子点数 = 1024**：不是全场景 20000 点都算完整 Stage2。

---

## 阅读建议

1. `run/demo.py` → 理解最简流程（无相机依赖）
2. `models/graspnet.py` → `pred_decode` 解码逻辑
3. `models/backbone.py` → 种子点如何生成
4. `models/modules.py` → 各子模块张量形状
5. `models/loss.py` → 损失与推理分支的对应
