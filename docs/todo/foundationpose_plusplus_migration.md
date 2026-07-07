# FoundationPose++ 架构理解与 Magpie 迁移

> 基于阅读 `/home/tsingtech/foundationpose-plus-plus` 完整源码后的分析。
> 旨在理清 FP++ 做了什么、哪些要搬、哪些不搬。

---

## 一、FP++ 完整架构

### 1.1 系统拓扑

```
┌───────────────────────────────────────────────────────────────┐
│  GPU 机器 (所有模型运行在同一台)                                 │
│                                                               │
│  Qwen2-VL   →  物体检测: bbox + 文字描述                        │
│  SAM-HQ     →  bbox → 精细 mask                               │
│  FoundationPose → register + track_seq (6D位姿估计)            │
│  Cutie      →  2D mask 传播跟踪                                │
│  Kalman6D   →  12D 状态滤波 + 双源融合                          │
│                                                               │
│  输入: 离线录制的 RealSense bag (RGB + depth + K)               │
│  输出: 逐帧 6D pose, 质量报告, 可视化视频                        │
└───────────────────────────────────────────────────────────────┘
```

**核心差异**: FP++ 是纯离线图像空间处理，没有 TF 树，没有机器人。所有校验都在像素空间。

### 1.2 数据流

```
                          ┌──────────────┐
  Qwen2-VL ─── bbox ────▶ │   SAM-HQ     │
                    ┌────▶ │  (bbox→mask) │
                    │      └──────┬───────┘
                    │             │ mask
                    │             ▼
                    │      ┌──────────────┐
                    │      │ FoundationPose│
                    │      │  register()   │
                    │      └──────┬───────┘
                    │             │ init_pose
                    │             ▼
                    │      ┌──────────────┐     ┌──────────────┐
                    │      │      KF      │     │    Cutie     │
                    │      │  initiate()   │     │ initialize() │
                    │      └──────┬───────┘     └──────┬───────┘
                    │             │                    │
  ═══════════════ Frame 1..N ═══════════════════════════════════
                    │             │                    │
                    │             │              Cutie.track()
                    │             │                    │
                    │             │              bbox_2d
                    │             │                    │
                    │             │    ┌───────────────┘
                    │             │    ▼
                    │             │ ┌─────────────────────┐
                    │             │ │ bbox校验 (面积比)      │
                    │             │ │ 深度校验 (tz)         │
                    │             │ │ 姿态预校正             │
                    │             │ └──────────┬──────────┘
                    │             │            │
                    │             ▼            ▼
                    │      ┌────────────────────────────┐
                    │      │   est.track_seq()           │
                    │      │   (track_one + verify +     │
                    │      │    re-register if lost)     │
                    │      └────────────┬───────────────┘
                    │                   │ pose_6d
                    │                   ▼
                    │            ┌─────────────────────────┐
                    │            │ KF 双源融合               │
                    │            │ kf.update(6D)            │
                    │            │ kf.update_from_xy(xy)   │
                    │            │ kf.predict() → next      │
                    │            └─────────────────────────┘
```

---

## 二、五个关键机制的深入理解

### 2.1 register() — 首次注册

```
输入: rgb, depth, K, mask

1. guess_translation:
   mask深度中值 → 反投影 → 初始 t
   
2. generate_random_pose_hypo:
   旋转采样 (icosphere + in-plane)
   按对称性聚类去重
   
3. RefineNet:
   每个假设: 渲染mesh → 对比observed depth → 迭代优化
   
4. ScoreNet:
   对每个精修后的假设打分

5. 选最高分的pose, 转回原始mesh坐标系
```

**耗时**: 首次 ~2s (取决于采样数)
**首次后**: mesh缓存命中, register约600ms

### 2.2 track_one() — 单帧跟踪

```
输入: rgb, depth, K, pose_last (上帧结果)

1. 从 pose_last 出发
2. RefineNet 迭代优化 (通常5次迭代)
3. 输出 refined pose
```

**耗时**: ~200ms
**前提**: pose_last 已经比较准, RefineNet 只做局部优化

### 2.3 track_seq() — 带质检的跟踪

```
track_one(rgb, depth, K) → refined_pose
   │
   ├── _is_lost():
   │   ‖pose[:3,3] − mask_centroid_3d‖ > 0.4×obj_diag
   │   → 位姿漂移了
   │
   └── _render_check():
       渲染mesh到图像 → 比较mask
       coverage < 0.55 → 覆盖不上了
       depth residual > 0.25×obj_diag → 深度对不上
   
   如果任一失败 → register()重定位 → anchor双方到centroid → 选好的那个
```

**返回值**: `(pose, quality_dict, lost_reason_or_None)`

### 2.4 Kalman 双源融合

```
同一个KF状态, 每帧融合两个测量源:

源1: track_seq输出的6D pose  →  kf.update(6D)
源2: Cutie中心反投影的(x,y)  →  kf.update_from_xy(xy)

反投影公式: tx = (cx - K_cx) × tz / fx
           ty = (cy - K_cy) × tz / fy
其中 tz 用的是 KF 当前估计的 tz (不是深度测量的)
```

**意义**: XY 精度同时被 FoundationPose (3D精确但慢) 和 Cutie (2D快但无深度) 约束。

### 2.5 丢失检测与恢复

FP++ 的恢复逻辑有多个层级：

```
Level 1: Cutie bbox 失效 (面积比 < 0.4 持续)
   → 用投影bbox当center → 仍可继续track_one → 但如果"恢复后的首帧"连续2帧都坏 → trigger

Level 2: consecutive_bad_frames ≥ 2
   → CutieReset: 用投影bbox生成矩形mask → 重新Cutie.initialize() → 清空KF协方差

Level 3: track_seq内部_lost或_verify_fail
   → 自动re-register → anchor仲裁 → 继续

Level 4: bbox_expansion_recovery (翻转恢复)
   → 直接re-register
```

---

## 三、Magpie 与 FP++ 的关键差异

| | FP++ | Magpie |
|---|---|---|
| **运行环境** | 离线, 录制的bag文件 | 在线, ROS2实时管道 |
| **坐标空间** | 纯图像/相机系 | 世界系 (base_link via TF) |
| **物体检测** | Qwen2-VL (单帧) | VLM (vlm_engine_pkg, 已有) |
| **2D跟踪** | Cutie (本地) | OSTrack → 改为 Cutie |
| **6D估计** | FoundationPose (同机) | FoundationPose (远程, magpie_srv ZMQ) |
| **卡尔曼** | 自己实现的12D KF | Kalman6D (已有, 需加update_from_xyz) |
| **底盘** | 无 | UR5 + 夹爪 |
| **任务** | 生成可视化视频 | 抓取执行 |

---

## 四、什么要搬，什么不搬

### 要搬的

| FP++ 机制 | Magpie 对应 | 原因 |
|-----------|------------|------|
| Cutie 2D mask跟踪 | tracking_pkg 重写 | 替代 OSTrack, 能直接给 mask |
| KF update_from_xy → update_from_xyz | Kalman6D 新增方法 | 双源融合提升 XY 精度 |
| 自适应 process_noise | Kalman6D 新增 | 高动态时响应更快 |
| track_seq quality字段 | Planner 直接读 | 已有, magpie_srv 返回 quality/lost |
| 连续失败计数 → re-register | Planner 状态机 | 核心恢复逻辑 |
| CutieReset (矩形mask重初始化) | tracking_pkg | Cutie内存污染时恢复 |

### 不搬的 (直接用现有组件替代)

| FP++ 机制 | Magpie 替代 | 原因 |
|-----------|------------|------|
| 3D→2D投影 bbox校验 | KF位置 vs Cutie+深度3D位置 (世界系直接比) | 不需要绕到图像空间 |
| `_render_check()` 渲染验证 | magpie_srv `track_seq` 的 `quality` 字段 | 服务端已做 |
| `_is_lost()` centroid验证 | 同上, `track_seq` 返回的 `lost` 字段 | 服务端已做 |
| `project_real_dims_bbox_to_2d` | 删除 | 世界系不需要 |
| 面积比 cutie_healthy 判断 | 世界系距离判断 | 更直接 |
| anchor 仲裁 | 不需要 | track_seq内部已处理 |
| 对称性约束 (spherical/cylindrical) | 暂不加 | 后续优化, 不影响主干 |

---

## 五、Magpie 简化后的世界系管线

```
初始化 (每物体一次):
  VLM → bbox → SAM-HQ(远程) → mask
    → FoundationPoseClient.register(K, rgb, depth, mask) → init_pose
    → KF.initiate(init_pose)
    → Cutie.initialize(rgb, mask)

逐帧跟踪:
  Cutie.track(rgb) → mask
    → mask内取深度中值 → 相机系3D点 → TF → base_link = P_cutie
    
  FoundationPoseClient.track_one(K, rgb, depth) → pose_6d
  
  KF.predict(dt)
  KF.update(pose_6d)              ← 6D全状态测量
  KF.update_xyz(P_cutie)          ← 3D位置测量 (来自Cutie+深度)
  KF.predict() → next frame

  丢失检测:
    ||P_kf - P_cutie|| > 阈值 OR track_seq.lost == true
    → 连续N帧 → re-register

  执行:
    KF.get_future_pose() → Planner → arm_cmd → UR5
```

简化后不需要的：
- 图像空间投影校验
- 面积比计算
- cutie_healthy flag (用世界系距离替换)
- 渲染验证 (服务端已做)
- centroid anchor (track_seq内部处理了)

---

## 六、待改造的 Magpie 模块

| 模块 | 当前 | 目标 |
|------|------|------|
| **tracking_pkg** | OSTrack → bbox | Cutie → mask + 转换3D |
| **Kalman6D** | update(6D) 单源 | 加 update_xyz(3D) 双源 + 自适应噪声 |
| **foundationpose_pkg** | 旧 REQ/REP client (协议不匹配) | 新 fp_client.py (已完成) + samhq_client.py (已完成) |
| **object_pose_pkg** | 深度投影3D (orientation=identity) | 被 FoundationPose + Cutie 替代 |
| **global_planner** | 3-DoF (死代码已预留6D接口) | 激活6D: 抓取轴计算, 姿态对齐, 丢失恢复 |
