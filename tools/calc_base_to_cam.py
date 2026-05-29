#!/usr/bin/env python3
import numpy as np
from scipy.spatial.transform import Rotation

# camera_link -> camera_color_optical_frame（来自 tf_echo）
T_cam_to_opt = np.array([
    [-0.002, -0.001,  1.000,  0.002],
    [-1.000, -0.007, -0.002, -0.014],
    [ 0.007, -1.000, -0.001,  0.000],
    [ 0.000,  0.000,  0.000,  1.000],
], dtype=float)

# base_link -> camera_color_optical_frame（你的标定外参）
t_base_to_opt = np.array([-0.689898, -0.178846, 0.505924], dtype=float)
q_base_to_opt = np.array([-0.979876, 0.015049, -0.035160, 0.195910], dtype=float)  # xyzw

R_base_to_opt = Rotation.from_quat(q_base_to_opt).as_matrix()
T_base_to_opt = np.eye(4, dtype=float)
T_base_to_opt[:3, :3] = R_base_to_opt
T_base_to_opt[:3, 3] = t_base_to_opt

# 计算 base_link -> camera_link
# T_base_to_opt = T_cam_to_opt @ T_base_to_cam
# => T_base_to_cam = inv(T_cam_to_opt) @ T_base_to_opt
T_base_to_cam = np.linalg.inv(T_cam_to_opt) @ T_base_to_opt

t = T_base_to_cam[:3, 3]
R = T_base_to_cam[:3, :3]
rot = Rotation.from_matrix(R)
q = rot.as_quat()          # xyzw
rpy_rad = rot.as_euler('xyz')
rpy_deg = np.degrees(rpy_rad)

print("base_link -> camera_link")
print("- Translation: [{:.6f}, {:.6f}, {:.6f}]".format(*t))
print("- Quaternion (xyzw): [{:.6f}, {:.6f}, {:.6f}, {:.6f}]".format(*q))
print("- RPY (rad):  [{:.6f}, {:.6f}, {:.6f}]".format(*rpy_rad))
print("- RPY (deg):  [{:.6f}, {:.6f}, {:.6f}]".format(*rpy_deg))
print("- Matrix:")
for row in T_base_to_cam:
    print("  {: .8f} {: .8f} {: .8f} {: .8f}".format(*row))

# 验证链式是否还原标定外参
T_check = T_cam_to_opt @ T_base_to_cam
print("\nmax |T_cam_to_opt @ T_base_to_cam - T_base_to_opt| =",
      np.max(np.abs(T_check - T_base_to_opt)))

