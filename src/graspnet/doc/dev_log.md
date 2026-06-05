# GraspNet 开发日志

## 2026-06-05: 点云 Dewarp (视角修正)

### 问题描述
Kinect 相机倾斜安装 (pitch=32.4°, roll=92.1°)，视野覆盖工作区域 ROI(266,352,1027,697)。
在此倾斜角下，GraspNet 几乎无法输出有效抓取框；只有相机接近垂直时才能正常工作。

### 根因分析
GraspNet 在 GraspNet-1Billion 数据集上训练，该数据集几乎全部为俯拍视角（相机垂直桌面）。倾斜相机产生的点云处于非标准相机坐标系中，与训练数据分布存在显著域差异 (domain gap)，导致模型无法泛化。

### 解决方案
**点云 Dewarp（桌面平面对齐）**：
1. RANSAC 平面拟合：从深度图中检测桌面平面，计算其法向量
2. 计算旋转矩阵 (Rodrigues)：将桌面法向量对齐到相机 Z 轴（模拟垂直俯拍视角）
3. 点云前处理：对网络输入点云应用旋转矩阵，使数据分布接近训练集
4. 抓取后处理：对预测抓取位姿应用逆旋转矩阵，恢复到原始相机坐标系

### 修改文件
| 文件 | 改动说明 |
|------|---------|
| `utils/pc_dewarp.py` | **新建** — `rotation_from_to()` + `compute_table_rotation()` |
| `run/demo_kinect_azure.py` | `to_end_points()` 新增 dewarp 逻辑，返回值增加旋转矩阵；`main()` 增加逆变换 |
| `run/demo_kinect_multi_object.py` | 新增 `--dewarp/--no_dewarp` 参数（默认开启），推理后逆变换抓取位姿 |
| `run/command_demo_kinect_multi.sh` | Shell 脚本添加 `--dewarp` 参数 |

### 核心逻辑
```
# RANSAC 拟合桌面平面法向量 n
R = rotation_from_to(n, [0,0,1])  # 3x3 旋转矩阵: n → Z轴

# 前处理：点云旋转到"俯拍视角"
cloud_dewarped = cloud_sampled @ R.T

# 推理
gg = infer_grasp(net, cloud_dewarped)

# 后处理：抓取位姿逆旋转回相机坐标系
inv_R_4x4 = [[R.T, 0], [0, 0, 0, 1]]
gg.transform(inv_R_4x4)
```

### 验证结果
- 旋转矩阵正交性 (R @ R.T ≈ I): ✓
- 行列式 det(R) ≈ 1: ✓
- 逆变换恢复原始法向量: ✓

### 使用方法
```bash
# 默认开启 dewarp（推荐）
bash run/command_demo_kinect_multi.sh

# 关闭 dewarp（回退原始行为，用于 A/B 对比）
# 在脚本中注释 --dewarp 行，或添加 --no_dewarp
```
