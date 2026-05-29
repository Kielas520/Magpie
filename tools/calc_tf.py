#!/usr/bin/env python3
"""计算 base_link 到 camera_link 的坐标变换"""

import numpy as np
from scipy.spatial.transform import Rotation

# 1. camera_link -> camera_color_optical_frame 的变换矩阵
T_camera_link_to_optical = np.array([
    [-0.002, -0.001,  1.000,  0.002],
    [-1.000, -0.007, -0.002, -0.014],
    [ 0.007, -1.000, -0.001,  0.000],
    [ 0.000,  0.000,  0.000,  1.000]
])

# 2. base_link -> camera_color_optical_frame 的变换矩阵
T_base_to_optical = np.array([
    [-0.996,  0.005,  0.085, -0.584],
    [-0.027,  0.930, -0.367, -0.147],
    [-0.081, -0.368, -0.926,  0.470],
    [ 0.000,  0.000,  0.000,  1.000]
])

# 3. 求 base_link -> camera_link
# 关系: T_base_to_optical = T_camera_link_to_optical @ T_base_to_camera_link
# 所以: T_base_to_camera_link = inv(T_camera_link_to_optical) @ T_base_to_optical
T_base_to_camera_link = np.linalg.inv(T_camera_link_to_optical) @ T_base_to_optical

# 提取平移和旋转
translation = T_base_to_camera_link[:3, 3]
R = T_base_to_camera_link[:3, :3]

# 四元数 (xyzw)
rot = Rotation.from_matrix(R)
quat_xyzw = rot.as_quat()  # scipy 默认 xyzw

# RPY 弧度与度
rpy_rad = rot.as_euler('xyz')  # roll, pitch, yaw
rpy_deg = np.degrees(rpy_rad)

print("=" * 60)
print("base_link 到 camera_link 的坐标变换")
print("=" * 60)
print("\n- Translation: [{:.6f}, {:.6f}, {:.6f}]".format(*translation))
print("- Rotation: in Quaternion (xyzw) [{:.6f}, {:.6f}, {:.6f}, {:.6f}]".format(*quat_xyzw))
print("- Rotation: in RPY (radian) [{:.6f}, {:.6f}, {:.6f}]".format(*rpy_rad))
print("- Rotation: in RPY (degree) [{:.6f}, {:.6f}, {:.6f}]".format(*rpy_deg))
print("- Matrix:")
for i, row in enumerate(T_base_to_camera_link):
    if i < 3:
        print(" {:7.3f} {:7.3f} {:7.3f} {:7.3f}".format(*row))
    else:
        print(" {:7.3f} {:7.3f} {:7.3f} {:7.3f}".format(*row))

# ========== 验证：链式变换应还原为 base -> optical ==========
# base -> optical = (camera_link -> optical) @ (base -> camera_link)
T_base_to_optical_recomputed = T_camera_link_to_optical @ T_base_to_camera_link
diff = np.abs(T_base_to_optical - T_base_to_optical_recomputed)
max_err = np.max(diff)
print("=" * 60)
print("验证：T_camera_link_to_optical @ T_base_to_camera_link 是否等于 T_base_to_optical")
print("=" * 60)
print("矩阵最大元素误差: {:.2e}".format(max_err))
print("结论: {}".format("✓ 一致，计算正确" if max_err < 1e-5 else "✗ 存在误差"))
# 旋转矩阵正交性检查
det_R = np.linalg.det(T_base_to_camera_link[:3, :3])
print("旋转矩阵行列式 (应为 1): {:.6f}".format(det_R))
print()
