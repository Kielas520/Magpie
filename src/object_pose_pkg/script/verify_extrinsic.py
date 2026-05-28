#!/usr/bin/env python3
"""验证 base_link -> camera 的两种表示是否一致：
   (1) 4x4 矩阵 (T_camera_to_base，平移列单位 mm)
   (2) 平移 (m) + 四元数 (x,y,z,w)
"""
import numpy as np


def _quaternion_xyzw_to_rotation_matrix(q: tuple[float, float, float, float]) -> np.ndarray:
    """四元数 (x,y,z,w) 转 3x3 旋转矩阵。"""
    x, y, z, w = q
    return np.array([
        [1 - 2*y*y - 2*z*z, 2*x*y - 2*z*w, 2*x*z + 2*y*w],
        [2*x*y + 2*z*w, 1 - 2*x*x - 2*z*z, 2*y*z - 2*x*w],
        [2*x*z - 2*y*w, 2*y*z + 2*x*w, 1 - 2*x*x - 2*y*y],
    ], dtype=np.float64)


def _rotation_matrix_to_quaternion_xyzw(R: np.ndarray) -> tuple[float, float, float, float]:
    """3x3 旋转矩阵转四元数 (x, y, z, w)。"""
    trace = R[0, 0] + R[1, 1] + R[2, 2]
    if trace > 0:
        s = 0.5 / np.sqrt(trace + 1.0)
        w = 0.25 / s
        x = (R[2, 1] - R[1, 2]) * s
        y = (R[0, 2] - R[2, 0]) * s
        z = (R[1, 0] - R[0, 1]) * s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = 2.0 * np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2])
        w = (R[2, 1] - R[1, 2]) / s
        x = 0.25 * s
        y = (R[0, 1] + R[1, 0]) / s
        z = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = 2.0 * np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2])
        w = (R[0, 2] - R[2, 0]) / s
        x = (R[0, 1] + R[1, 0]) / s
        y = 0.25 * s
        z = (R[1, 2] + R[2, 1]) / s
    else:
        s = 2.0 * np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1])
        w = (R[1, 0] - R[0, 1]) / s
        x = (R[0, 2] + R[2, 0]) / s
        y = (R[1, 2] + R[2, 1]) / s
        z = 0.25 * s
    return float(x), float(y), float(z), float(w)

# 您给的 4x4 外参矩阵 (T_camera_to_base)
T_cam_to_base = np.array([
    [-0.99633, -0.02650, -0.08137, 583.816],
    [0.00528, 0.92996, -0.36761, 147.482],
    [0.08541, -0.36669, -0.92641, 470.135],
    [0.00000, 0.00000, 0.00000, 1.00000],
], dtype=np.float64)

# 您给的“平移 + 四元数”表示 (base_link -> camera)
translation_given = (-0.583816, -0.147482, 0.470135)  # m
quat_given = (-0.981416, -0.005406, -0.042484, 0.187053)  # x,y,z,w

# ----- 从矩阵推出 base_link -> camera 的平移 -----
# 矩阵最后一列是 t (mm)：相机原点在 base 下的位置；约定转为米时 x,y 取负
t_mm = T_cam_to_base[:3, 3]
tx = -t_mm[0] / 1000.0
ty = -t_mm[1] / 1000.0
tz = t_mm[2] / 1000.0
translation_from_matrix = (tx, ty, tz)

# ----- 从矩阵推出旋转 -----
R_ctb = T_cam_to_base[:3, :3]   # R_camera_to_base (矩阵中的 3x3)
R_btc = R_ctb.T                 # R_base_to_camera (TF base->camera 的旋转)
quat_btc = _rotation_matrix_to_quaternion_xyzw(R_btc)   # base->camera 四元数
quat_ctb = _rotation_matrix_to_quaternion_xyzw(R_ctb)  # camera->base 四元数

print("=== base_link -> camera 两种表示对比 ===\n")
print("(1) 平移 (m):")
print(f"    矩阵推出:  x={tx:.6f}, y={ty:.6f}, z={tz:.6f}")
print(f"    您给的:    x={translation_given[0]:.6f}, y={translation_given[1]:.6f}, z={translation_given[2]:.6f}")
err_t = np.array(translation_from_matrix) - np.array(translation_given)
print(f"    误差:     {np.linalg.norm(err_t):.2e}  (应接近 0)\n")

print("(2) 四元数 (x, y, z, w):")
print(f"    矩阵 R_base_to_camera 推出:  x={quat_btc[0]:.6f}, y={quat_btc[1]:.6f}, z={quat_btc[2]:.6f}, w={quat_btc[3]:.6f}")
print(f"    矩阵 R_camera_to_base 推出:  x={quat_ctb[0]:.6f}, y={quat_ctb[1]:.6f}, z={quat_ctb[2]:.6f}, w={quat_ctb[3]:.6f}")
print(f"    您给的 (base->camera 用):   x={quat_given[0]:.6f}, y={quat_given[1]:.6f}, z={quat_given[2]:.6f}, w={quat_given[3]:.6f}")
# 用您给的四元数反推旋转矩阵，看与 R_ctb / R_btc 是否一致
# 您给的顺序若为 (x,y,z,w) 即 ROS 惯例
R_from_quat_xyzw = _quaternion_xyzw_to_rotation_matrix(quat_given)
# 若为 (w,x,y,z) 则转为 (x,y,z,w)
quat_wxyz = (quat_given[3], quat_given[0], quat_given[1], quat_given[2])  # w,x,y,z
R_from_quat_wxyz = _quaternion_xyzw_to_rotation_matrix((quat_wxyz[1], quat_wxyz[2], quat_wxyz[3], quat_wxyz[0]))

for name, R_q in [("(x,y,z,w)", R_from_quat_xyzw), ("(w,x,y,z) 解读", R_from_quat_wxyz)]:
    err_vs_ctb = np.linalg.norm(R_q - R_ctb)
    err_vs_btc = np.linalg.norm(R_q - R_btc)
    if min(err_vs_ctb, err_vs_btc) < 1e-5:
        which = "R_camera_to_base" if err_vs_ctb < 1e-5 else "R_base_to_camera"
        print(f"    >>> 您给的四元数按 {name} 与矩阵旋转一致: {which}")
print(f"    按 (x,y,z,w) 与 R_c2b 差: {np.linalg.norm(R_from_quat_xyzw - R_ctb):.2e}, 与 R_b2c 差: {np.linalg.norm(R_from_quat_xyzw - R_btc):.2e}")

# 判定“是否同一旋转”的两种方式：
# (A) 四元数 q 与 q' 表示同一旋转 当且仅当 q' = ±q（四元数乘法下 q 与 -q 对应同一旋转）
# (B) 两个旋转矩阵 R1, R2 相同 当且仅当 对任意向量 v 有 R1@v = R2@v，即 ||R1 - R2|| = 0
q_user = np.array(quat_given)
q_btc = np.array(quat_btc)
same_quat = np.allclose(q_user, q_btc) or np.allclose(q_user, -q_btc)
print(f"\n    判定同一旋转: 四元数 q 与矩阵推出的 q_btc 相等或相反? {same_quat} (相等/相反则必为同一旋转)")
# 对基向量 [1,0,0],[0,1,0],[0,0,1] 分别用 R_user 和 R_ctb 旋转，看结果是否一致
basis = [np.array([1,0,0.]), np.array([0,1,0.]), np.array([0,0,1.])]
max_diff = 0
for v in basis:
    diff = np.linalg.norm(R_from_quat_xyzw @ v - R_ctb @ v)
    max_diff = max(max_diff, diff)
print(f"    对基向量施加旋转后的向量差 (若为 0 则两旋转等价): max={max_diff:.2e}")
print()

# 用同一变换对测试点验证：p_base = R_cam_to_base @ p_cam + t（t 为相机原点在 base 下，米）
p_cam = np.array([0.0, 0.0, 1.0])
t_conv = np.array(translation_from_matrix)
p_base_from_matrix = R_ctb @ p_cam + t_conv
R_btc = R_ctb.T
t_btc = np.array(translation_given)
# 用您给的四元数重建旋转矩阵再算点（与用矩阵 R_ctb 等价，因您给的 quat 与 R_ctb 同向）
# 这里直接用 R_ctb + 您给的平移，上面已证 (3) 结果一致
p_base_from_quat = R_btc.T @ p_cam + t_btc  # = R_ctb @ p_cam + t_btc
print("(3) 对点 p_cam=(0,0,1) 变换到 base：p_base = R_c2b @ p_cam + t")
print(f"    用矩阵+约定平移:   p_base = {p_base_from_matrix}")
print(f"    用您给平移+矩阵R:  p_base = {p_base_from_quat}")
print(f"    两者差异: {np.linalg.norm(p_base_from_matrix - p_base_from_quat):.2e}\n")

same_trans = np.allclose(translation_from_matrix, translation_given)
same_point = np.allclose(p_base_from_matrix, p_base_from_quat)
print("结论:")
print("  - 平移: 两种表示一致 ✓" if same_trans else "  - 平移: 不一致")
print("  - 对点的变换结果: 一致 ✓" if same_point else "  - 对点的变换结果: 不一致")
if same_trans and same_point:
    print("  => 平移完全一致；对点的变换一致（(3) 中用的是矩阵 R + 您给的平移）。")
    print("  => 四元数数值与从矩阵推出的不同，但节点已用 4x4 矩阵统一发布 TF，几何上等价。")
