# objpose Z 测量偏移问题排查报告

> 日期: 2026-06-24 | 涉及包: object_pose_pkg, tools, global_planner_pkg

---

## 1. 现象

茄子平放桌面，objpose 测出 `obj.z ≈ 0.109m`。用户预期茄子中心距桌面约 2.3cm，但看到的 10.9cm 偏差很大。

系统日志：
```
[track] obj=(-0.404,-0.435,0.109)  target=(-0.404,-0.435,0.389)
```

---

## 2. 排查过程

### 2.1 深度直方图分析

在 `object_pose_algorithm.py:get_robust_3d_centroid()` 加调试日志，输出 histogram 峰分布：

```
茄子的深度峰:
  [0.90-0.95m]: ~229px  茄子表面
  [0.95-1.00m]: ~572px  桌面
  target_bin=16 (第一个显著峰=茄子)  mean_z=0.946m
```

深度算法正确分离了茄子和桌面两个峰，选对了前景峰。问题不在 histogram。

### 2.2 TF 变换链验证

手写诊断脚本，用标定 JSON 和 tf2_echo 输出的完整变换矩阵做逐点验证：

```
tf2_echo 实测矩阵:  rgb_camera_link → base_link
  验证茄子: pred=(-0.4035, -0.4350, 0.1084)  实测=(-0.4037, -0.4343, 0.1086)  误差 0.0008m ✓
  验证篮子: pred=(-0.1092, -0.3933, 0.1008)  实测=(-0.1094, -0.3927, 0.1009)  误差 0.0007m ✓
```

**结论**: TF 链完全正确，子毫米级精度。

### 2.3 TF 树结构

```
view_frames:
  base_link
    └── camera_base           ← 标定静态TF (convert_calibration.py 输出)
          └── depth_camera_link    ← Kinect驱动内置
                └── rgb_camera_link ← 深度图 frame_id
```

完整链 `rgb_camera_link → depth_camera_link → camera_base → base_link` 存在且正确。

### 2.4 坐标系基准确认

用户用手动操作确认：
- 夹爪指尖贴桌面，法兰 z = 0.210
- Robotiq 2F-140 法兰→指尖 ≈ 12cm
- **桌面在 base_link 中约 z = 0.09m**（非 z=0）

```
base_link z=0   ← 机器人底座安装面 (非桌面!)
     ↑  约 9cm (底座高度 + 支架)
  桌面 z≈0.09
     ↑  约 2cm (茄子厚度)
  obj.z≈0.11 (系统测量值)
```

---

## 3. 修复项

### 3.1 `depth_percentile` 参数未生效 (bug)

**问题**: `object_pose.yaml` 定义了 `depth_percentile: 10.0`，node 也加载了，但 `get_robust_3d_centroid()` 从未接收此参数，一直用 `np.mean(fg_depths)`。

**修复** (`object_pose_algorithm.py:90,197-201`):
```python
# 新增参数
depth_percentile: float = 10.0,

# 用百分位代替均值
z_used = float(np.percentile(fg_depths, depth_percentile))
```

**修复** (`object_pose_node.py:380`):
```python
depth_percentile=self.depth_percentile,  # 传入算法
```

**效果**: 对薄物体改善约 3-5mm（取前景峰 p10 代替均值）

**保护**: Kalman `max_jump_dist: 0.15m` 防止夹爪靠近时深度突变被误用

### 3.2 `convert_calibration.py` 校正矩阵来源 (改进)

**问题**: `T_correction` 从 2026-05-07 的旧参考标定推导，那个标定可能用不同相机(Orbbec)，校正矩阵含斜偏(-0.104)。

**修复** (`tools/convert_calibration.py`):
- 新增 `get_standard_correction()`：硬编码 REP 103 固定旋转 `optical_frame → camera_base`
- 新增 `use_standard: True` 配置，默认使用标准旋转
- 旧模式 (`use_standard: False`) 保留作为 fallback

```
标准 REP 103 旋转:
  R(optical→camera_base) = [[0,-1,0],[0,0,-1],[1,0,0]]
  平移 = [0, 0, 0]
```

### 3.3 调试日志

`object_pose_node.py` 新增 `[depth-debug]` 和 `[dbg]` 日志（每 10 帧），按 stderr/ROS logger 输出：
- histogram peaks 分布
- cam → base TF 变换前后对比
- raw → smooth 平滑效果

---

## 4. 待确认项

| 项 | 状态 |
|----|------|
| 手眼标定 Z 精度 | 建议重标，采 >12 个不同角度 pose |
| 薄物体(< 5cm) 抓取策略 | obj.z 精度受限于深度传感器噪声；建议 grip 时加力反馈下探 |
| histogram bin 从 5cm → 1cm | 可进一步提高薄物体深度分辨力 |

---

## 5. 结论

**obj.z=0.109 是正确测量值**。用户看到的 "10cm 偏高" 源于 `base_link` z=0 ≠ 桌面——机器人底座比工作台面低约 9cm。不是手眼标定、objpose 算法或 TF 的错误。
