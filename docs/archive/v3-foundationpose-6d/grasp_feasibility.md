# 抓取截面可行性检测: 物体 Bounding Box + 夹爪宽度约束

> 保证夹爪张得开、抓得住。不满足则换候选轴，都不行就取消任务。

---

## 一、问题

之前的 6D 设计只解决了 **姿态对齐**（末端 Z 轴指向下探方向），但没有判断 **夹爪能不能张开包住物体**。

例如: 长方形物体，长边 20cm，短边 5cm。夹爪开口 8cm。必须抓短边方向。

---

## 二、Box 尺寸的来源与传递

### 2.1 尺寸获取

Coordinator init 时读 mesh 包围盒:

```python
mesh = trimesh.load(mesh_path)
dims = mesh.bounding_box.extents  # [dx, dy, dz] 米
```

### 2.2 下传路径

```
Coordinator init
  │  dims = mesh.bounding_box.extents
  │  存入 session.dims
  │
  ├─ 发布 /object_pose/target 时附带:
  │     ObjectPose.pose.dimensions = dims  (新字段)
  │
  └─ 发布 /object_pose/cutie_pos 时附带:
        ObjectPose.pose.dimensions = dims  (同样值, 常量)
        ↓
    Kalman 接收 → 纯透传缓存 → 发布 /object_pose/predicted 时原样塞回
        ↓
    Planner 读取
```

### 2.3 ObjectPose.msg 改动

```msg
std_msgs/Header header
string item
geometry_msgs/Pose pose
float32[3] dimensions   # 新增: 物体包围盒尺寸 [dx, dy, dz] 米
```

### 2.4 Kalman 处理

Kalman 不做滤波，只缓存 dims。收到任何消息更新 cache，输出时附加。

---

## 三、抓取可行性算法

### 3.1 核心思路

以下探轴为法向量做切平面，将物体三轴投影到这个平面上，得到 2D 矩形的两条边。**短边 < 夹爪最大开口宽度 → 可以抓。**

### 3.2 算法

```python
def check_grasp_feasibility(R_obj, dims, approach_axis, gripper_width):
    """
    R_obj:        3×3 物体→世界旋转矩阵
    dims:         [dx, dy, dz] 物体包围盒
    approach_axis: 世界系下探轴单位向量
    gripper_width: 夹爪最大张开宽度 (m)
    
    → (feasible, grasp_x_axis, reason)
    """

    # 1. 物体三轴在法平面上的投影长度
    proj_lens = []
    for i in range(3):
        obj_axis = R_obj[:, i]                    # 物体轴(世界系)
        cos = abs(np.dot(obj_axis, approach_axis))
        proj = dims[i] * np.sqrt(max(1 - cos**2, 0))  # 投影到法平面
        proj_lens.append(proj)

    # 2. 2D 矩形的两条边长 ≈ 最小的两个投影长度
    sorted_idx = np.argsort(proj_lens)
    short_idx = sorted_idx[0]           # 最短边对应的物体轴
    second_idx = sorted_idx[1]
    short_width = proj_lens[short_idx]
    second_width = proj_lens[second_idx]

    # 3. 可行性判断
    if short_width > gripper_width:
        return (False, None,
                f"截面 {short_width:.3f}m×{second_width:.3f}m, "
                f"最短边 {short_width:.3f}m > 夹爪 {gripper_width:.3f}m")

    # 4. 夹爪 X 轴 = 最短边的法平面投影方向
    obj_axis = R_obj[:, short_idx]
    grasp_x = obj_axis - np.dot(obj_axis, approach_axis) * approach_axis
    grasp_x = grasp_x / np.linalg.norm(grasp_x)

    return (True, grasp_x,
            f"截面 {short_width:.3f}m×{second_width:.3f}m, 沿最短边 {short_width:.3f}m")
```

### 3.3 集成到候选轴搜索

```python
def compute_approach_axis_and_grasp(R_obj, dims, gripper_width):
    """
    遍历候选下探轴, 找到第一个可行的抓取方案。
    都不行 → 取消任务。
    """
    candidates = [[0,0,-1], [0,-1,0], [-1,0,0], [0,1,0], [1,0,0]]

    for cand in candidates:
        # 找物体轴中与候选最接近的作为下探轴
        approach = best_match(cand, R_obj)

        # 检查可行性
        feasible, grasp_x, reason = check_grasp_feasibility(
            R_obj, dims, approach, gripper_width
        )

        if feasible:
            return (approach, grasp_x, reason)

    # 全都不行
    log.error(f"所有候选轴均不可行: gripper_width={gripper_width}, dims={dims}")
    return (None, None, "abort")
```

---

## 四、末端姿态构建

```python
def build_grip_pose(approach_axis, grasp_x, obj_position, grip_depth):
    Z_ee = -approach_axis
    X_ee = grasp_x
    Y_ee = np.cross(Z_ee, X_ee)
    Y_ee /= np.linalg.norm(Y_ee)

    R_ee = np.column_stack([X_ee, Y_ee, Z_ee])
    quat = rotation_to_quaternion(R_ee)

    pos = obj_position + approach_axis * grip_depth
    return pos, quat
```

---

## 五、TCP yaw 限位保护

夹爪 X 轴可正可反（抓同一个物体可以翻转 180°）。选取离当前末端 yaw 最近的方向:

```python
def select_nearest_yaw(current_quat, target_quat, approach_axis):
    yaw_0 = project_yaw(target_quat, approach_axis)
    yaw_1 = yaw_0 + np.pi   # 翻转 180°

    cur_yaw = project_yaw(current_quat, approach_axis)

    d0 = abs(yaw_diff(cur_yaw, yaw_0))
    d1 = abs(yaw_diff(cur_yaw, yaw_1))

    if d0 < d1:
        return target_quat
    else:
        return flip_180(target_quat, approach_axis)
```

---

## 六、参数

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `gripper_width` | `0.08` | 夹爪最大张开宽度 (m)，Robotiq 2F-140 是 0.14m |
| `candidate_axes` | `[[0,0,-1],[0,-1,0],[-1,0,0],[0,1,0],[1,0,0]]` | 候选下探轴(世界系) |

---

## 七、改动清单

| 文件 | 改动 |
|------|------|
| `ObjectPose.msg` | 新增 `float32[3] dimensions` |
| `foundation_pose_coordinator.py` | init 时读 mesh bounds, 发布时附带 dims |
| `kalman_predictor_node.py` | 透传 dims 到 /predicted |
| `axis_align.py` | 新增 `check_grasp_feasibility()` |
| `global_planner_node.py` | 调用可行性检测, 构建抓取姿态, yaw 限位 |
| `global_planner.yaml` | 新增 `gripper_width`, `candidate_axes` |
