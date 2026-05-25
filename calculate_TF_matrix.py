#!/usr/bin/env python3
# Translation
# 	x: -0.689350
# 	y: -0.162119
# 	z: 0.567465
# Rotation
# 	x: -0.981339
# 	y: 0.018138
# 	z: -0.062063
# 	w: 0.181090
"""
已知：
- camera_color_optical_frame 相对于 base_link 的位姿：
    Translation: [-0.689350, -0.162119, 0.567465]
    Rotation (xyzw): [-0.981339, 0.018138, -0.062063, 0.181090]
- Camera_link 相对于 camera_color_optical_frame 的位姿：
    Translation: [-0.014, 0.000, -0.002]
    Rotation (xyzw): [0.501, -0.499, 0.502, 0.498]

目标：
1) 计算 camera_link 相对于 base_link 的位姿。
"""

import numpy as np
from scipy.spatial.transform import Rotation


def make_T(t_xyz, q_xyzw):
    """由平移 + 四元数构造 4x4 齐次变换矩阵."""
    t = np.asarray(t_xyz, dtype=float).reshape(3)
    q = np.asarray(q_xyzw, dtype=float).reshape(4)
    R = Rotation.from_quat(q).as_matrix()
    T = np.eye(4, dtype=float)
    T[:3, :3] = R
    T[:3, 3] = t
    return T


def invert_T(T):
    """求 4x4 齐次变换矩阵的逆."""
    R = T[:3, :3]
    t = T[:3, 3]
    T_inv = np.eye(4, dtype=float)
    T_inv[:3, :3] = R.T
    T_inv[:3, 3] = -R.T @ t
    return T_inv


def T_to_t_q(T):
    """从 4x4 齐次变换矩阵中提取平移和四元数（xyzw）."""
    t = T[:3, 3]
    R = T[:3, :3]
    q = Rotation.from_matrix(R).as_quat()  # xyzw
    return t, q


def main():
    # ------------------ 已知量（以上方注释为准） ------------------
    # T_base_link_camera_color_optical_frame
    t_base_optical = [-0.689350, -0.162119, 0.567465]
    q_base_optical = [-0.981339, 0.018138, -0.062063, 0.181090]  # xyzw

    # T_camera_color_optical_frame_camera_link
    t_optical_link = [-0.014, 0.0, -0.002]
    q_optical_link = [0.501, -0.499, 0.502, 0.498]  # xyzw

    T_base_optical = make_T(t_base_optical, q_base_optical)
    T_optical_link = make_T(t_optical_link, q_optical_link)

    # 目标：T_base_link_camera_link
    T_base_link = T_base_optical @ T_optical_link
    t_base_link, q_base_link = T_to_t_q(T_base_link)
    rpy_base_link = Rotation.from_quat(q_base_link).as_euler("xyz", degrees=False)

    # ------------------ 打印标准结果 ------------------
    np.set_printoptions(precision=6, suppress=True)

    print("=" * 60)
    print("标准结果：camera_link 相对于 base_link")
    print("Translation (x y z): [{:.6f}, {:.6f}, {:.6f}]".format(*t_base_link))
    print(
        "Quaternion  (x y z w): [{:.6f}, {:.6f}, {:.6f}, {:.6f}]".format(
            *q_base_link
        )
    )
    print(
        "RPY (rad, xyz): [{:.6f}, {:.6f}, {:.6f}]".format(
            *rpy_base_link
        )
    )

    print("\nT_base_link_camera_link (4x4):")
    for row in T_base_link:
        print("  {: .6f} {: .6f} {: .6f} {: .6f}".format(*row))

    print("\n可直接用于 static_transform_publisher：")
    print(
        "ros2 run tf2_ros static_transform_publisher "
        "{:.6f} {:.6f} {:.6f} {:.6f} {:.6f} {:.6f} {:.6f} "
        "base_link camera_link".format(
            t_base_link[0],
            t_base_link[1],
            t_base_link[2],
            q_base_link[0],
            q_base_link[1],
            q_base_link[2],
            q_base_link[3],
        )
    )


if __name__ == "__main__":
    main()

