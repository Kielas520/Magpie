# Kalman6D 改造: 双源异步融合 + 相机系滤波

> 配合 FoundationPose + Cutie 管线设计，Kalman 从单源 12D 前馈滤波器变为双源 15D 纯滤波。
> 核心变化: 加 offset 状态、去前馈、加 `update_xyz`、滤波空间改为相机系。

---

## 一、改造对比

| | 旧 Kalman6D | 新 Kalman6D |
|---|---|---|
| **状态维度** | 12D | 15D (加 `ox, oy, oz`) |
| **前馈预测** | `get_future_pose()` + predict_mode + manual_predict_time + system_delay + DETECTING warmup | **全部删除**，前馈移到 global_planner |
| **测量源** | 单源: `/object_pose/target` → `update(6D)` | 双源: `/target` → `update_6d` + `/cutie_pos` → `update_xyz` |
| **滤波坐标** | base_link (世界系) | **相机系** (`camera_color_optical_frame`)，输出时 TF 转 base_link |
| **噪声设计** | 固定轴噪声 | XY/Z 分轴噪声 + offset 自适应收敛 |

## 二、状态定义

```
X[15] = [x, vx, y, vy, z, vz, roll, vroll, pitch, vpitch, yaw, vyaw, ox, oy, oz]

索引:
  0:  x       相机系下物体原点 X (m)
  1:  vx      相机系下物体速度 X (m/s)
  2:  y       相机系下物体原点 Y (m)
  3:  vy      相机系下物体速度 Y (m/s)
  4:  z       相机系下物体原点 Z (m, 深度方向)
  5:  vz      相机系下物体速度 Z (m/s)
  6:  roll    欧拉角 roll (rad)
  7:  vroll   角速度 roll (rad/s)
  8:  pitch   欧拉角 pitch (rad)
  9:  vpitch  角速度 pitch (rad/s)
 10:  yaw     欧拉角 yaw (rad)
 11:  vyaw    角速度 yaw (rad/s)
 12:  ox      Cutie面点 → 原点 在相机系下的 X 偏移 (m, 近常量)
 13:  oy      Cutie面点 → 原点 在相机系下的 Y 偏移 (m, 近常量)
 14:  oz      Cutie面点 → 原点 在相机系下的 Z 偏移 (m, 近常量)
```

**物理含义**:
- 前 12D = 物体 mesh 原点在相机系下的运动状态 (CV model)
- 后 3D = Cutie 看到的物体表面点 与 物体原点 之间的固定偏差。offset 是"传感器的叠加渲染误差"，不是真实几何量。用极小噪声约束 (`q_offset = 1e-6`) 表示几乎不变。

## 三、F 矩阵 (状态转移)

```python
# predict(dt) 中 F 为 15×15 单位矩阵 + 6对 2×2 CV 块:

for i in range(6):                    # 6对 [pos, vel]
    base = i * 2
    F[base, base] = 1.0
    F[base, base + 1] = dt           # pos_{t+1} = pos_t + vel_t * dt
    F[base + 1, base + 1] = 1.0      # vel_{t+1} = vel_t

# offset 恒等 (无速度模型)
F[12, 12] = 1.0
F[13, 13] = 1.0
F[14, 14] = 1.0
```

## 四、测量方程

### 4.1 update_6d — FP 全姿态测量

```python
def update_6d(self, pos, quat, r_xyz, r_rot):
    """
    观测: FoundationPose track_one 输出的 6D pose (相机系)
    只更新前 12 维 (原点位置 + 姿态), offset 不受影响。
    """

    # 测量向量 Z[6] = [x, y, z, roll, pitch, yaw]
    euler = quat_to_euler(quat)

    # H_6d: 6×15, 只抓前 12 维
    H_6d[0,0]=1; H_6d[1,2]=1; H_6d[2,4]=1         # pos
    H_6d[3,6]=1; H_6d[4,8]=1; H_6d[5,10]=1         # rot
    # offset三列全0: FP 测量不碰 offset

    # R_6d: 对角 [r_xyz², r_xyz², r_xyz², r_rot², r_rot², r_rot²]

    # 欧拉角 wrap
    for i in range(3,6):
        while Y[i] >  π: Y[i] -= 2π
        while Y[i] < -π: Y[i] += 2π

    _fast_ekf_update_inplace(X, P, H_6d, R_6d, Y, I)
```

### 4.2 update_xyz — Cutie 位置测量

```python
def update_xyz(self, pos, r_xy, r_z):
    """
    观测: Cutie mask + depth → 3D 点 (相机系)
    H captures X[0]+X[12], X[2]+X[13], X[4]+X[14]
    即原点 + offset = Cutie 实测点。
    """

    # H_xyz: 3×15
    H_xyz[0, 0]=1;  H_xyz[0, 12]=1    # x + ox
    H_xyz[1, 2]=1;  H_xyz[1, 13]=1    # y + oy
    H_xyz[2, 4]=1;  H_xyz[2, 14]=1    # z + oz

    # R_xyz: 对角 [r_xy², r_xy², r_z²]

    _fast_ekf_update_inplace(X, P, H_xyz, R_xyz, Y, I)
```

## 五、Q 矩阵 (过程噪声)

```python
# predict(dt) 中 Q 为 15×15:
# 前 12 维: 与目前一致的 CWNA 模型 (dt³/3, dt²/2, dt)
# offset 3 维: 极小对角噪声

Q[12, 12] = Q[13, 13] = Q[14, 14] = q_offset
# q_offset = 1e-6, 从 ROS param 读取
```

## 六、输出

```python
def get_state(self) -> tuple[np.ndarray, np.ndarray]:
    """返回物体原点在相机系下的滤波位姿。不做任何前馈推测。"""
    pos = np.array([self.X[0], self.X[2], self.X[4]])       # 原点位置
    euler = np.array([self.X[6], self.X[8], self.X[10]])    # 姿态
    quat = self.euler_to_quat(euler)
    return pos, quat
```

输出时节点侧做 TF:
```python
# kalman_predictor_node.py timer_cb:
pos_cam, quat_cam = kf.get_state()
pos_base, quat_base = tf_camera_to_base_link(pos_cam, quat_cam)
publish ObjectPoseArray(frame_id="base_link", pos=pos_base, quat=quat_base)
```

## 七、节点改动

```python
# 新增订阅
self.create_subscription(ObjectPoseArray, "/object_pose/cutie_pos",
                         self._on_cutie_pos, qos)

def _on_cutie_pos(self, msg):
    for obj in msg.objects:
        kf = self._trackers.get(obj.item)
        if kf is None:
            continue
        dt = now - self._last_predict_time.get(obj.item, now)
        if dt > 0:
            kf.predict(dt, ..., offset_noise=self._q_offset)
        kf.update_xyz(
            np.array([obj.pose.position.x, obj.pose.position.y, obj.pose.position.z]),
            r_xy=self._r_cutie_xy, r_z=self._r_cutie_z
        )
        self._last_predict_time[obj.item] = now
```

## 八、删除内容清单

| 删除 | 位置 | 原因 |
|------|------|------|
| `get_future_pose()` | kalman6D.py | 前馈移到 planner |
| `predict_mode` / `manual_predict_time` / `system_delay` | kalman6D.py | 同上 |
| `set_predict_mode()` | kalman6D.py | 同上 |
| `DETECTING_THRESHOLD` / `frame_count` 拦截 | kalman6D.py | 不需要预热 |
| `predict_mode`, `manual_predict_time` 参数声明 | kalman_predictor_node.py | 同上 |
| `_param_callback` 对应分支 | kalman_predictor_node.py | 同上 |
| `kalman3D.py` | 整个文件 | 不再使用 |

## 九、新增参数

```yaml
# kalman_predictor.yaml
r_cutie_xy: 0.003       # Cutie XY 测量噪声 (mask 中心很准)
r_cutie_z: 0.03         # Cutie Z 测量噪声 (深度传感器大)
q_offset: 1e-6          # offset 过程噪声 (极小, 几乎不变)

# 新增话题
cutie_pose_topic: "/object_pose/cutie_pos"
```

## 十、Numba 预热

```python
def _warmup_jit(self):
    # 原有 6D update 预热 ...
    
    # 新增: 3D update 预热, 避免首帧 JIT delay
    dummy_H3 = np.zeros((3, 15), dtype=np.float64)
    dummy_H3[0,0]=dummy_H3[1,2]=dummy_H3[2,4]=1.0
    dummy_H3[0,12]=dummy_H3[1,13]=dummy_H3[2,14]=1.0
    dummy_Y3 = np.zeros(3, dtype=np.float64)
    dummy_R3 = np.eye(3, dtype=np.float64)
    _fast_ekf_update_inplace(self.X, self.P, dummy_H3, dummy_R3, dummy_Y3, self.I)
```
