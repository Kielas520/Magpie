"""
UR5 本地数值 IK 求解器 (Newton-Raphson + Jacobian 伪逆 + 多种子)

完全不依赖 UR5 控制器的 RTDE 脚本通道，在 Python 侧完成逆运动学求解。
"""

import math
import random
import numpy as np


# ── UR5 DH parameters (modified, per UR5 specification) ────
UR5_DH = [
    (0.0,      0.089159,  math.pi / 2),   # joint 1: shoulder_pan
    (-0.425,   0.0,       0.0),            # joint 2: shoulder_lift
    (-0.39225, 0.0,       0.0),            # joint 3: elbow
    (0.0,      0.10915,   math.pi / 2),   # joint 4: wrist_1
    (0.0,      0.09465,  -math.pi / 2),   # joint 5: wrist_2
    (0.0,      0.0823,    0.0),            # joint 6: wrist_3
]

# UR5 joint limits (±2π for all)
UR5_Q_MIN = [-2.0 * math.pi] * 6
UR5_Q_MAX = [2.0 * math.pi] * 6


def _clip_q(q: np.ndarray) -> np.ndarray:
    """Clamp joint angles to UR5 limits."""
    return np.clip(q, UR5_Q_MIN, UR5_Q_MAX)


def _dh_transform(a, d, alpha, theta):
    """Return 4x4 homogeneous transform for one DH row."""
    ct, st = math.cos(theta), math.sin(theta)
    ca, sa = math.cos(alpha), math.sin(alpha)
    return np.array([
        [ct, -st * ca,  st * sa, a * ct],
        [st,  ct * ca, -ct * sa, a * st],
        [0.0,      sa,      ca,      d],
        [0.0,     0.0,     0.0,    1.0],
    ])


def ur5_forward_kinematics(q):
    """FK: joint angles [q1..q6] → 4×4 T_base→flange."""
    T = np.eye(4)
    for i, theta in enumerate(q):
        a, d, alpha = UR5_DH[i]
        T = T @ _dh_transform(a, d, alpha, theta)
    return T


def ur5_jacobian(q):
    """Geometric Jacobian (6×6) at joint configuration q."""
    T_0_i = [np.eye(4)]
    T = np.eye(4)
    for i in range(6):
        a, d, alpha = UR5_DH[i]
        T = T @ _dh_transform(a, d, alpha, q[i])
        T_0_i.append(np.copy(T))
    o_n = T_0_i[6][:3, 3]
    z = [T_0_i[i][:3, 2] for i in range(6)]
    J = np.zeros((6, 6))
    for i in range(6):
        o_i = T_0_i[i][:3, 3]
        J[:3, i] = np.cross(z[i], o_n - o_i)
        J[3:, i] = z[i]
    return J


def axis_angle_to_rotmat(rx, ry, rz):
    angle = math.sqrt(rx * rx + ry * ry + rz * rz)
    if angle < 1e-12:
        return np.eye(3)
    kx, ky, kz = rx / angle, ry / angle, rz / angle
    c, s = math.cos(angle), math.sin(angle)
    v = 1.0 - c
    return np.array([
        [kx*kx*v + c,    kx*ky*v - kz*s, kx*kz*v + ky*s],
        [kx*ky*v + kz*s, ky*ky*v + c,    ky*kz*v - kx*s],
        [kx*kz*v - ky*s, ky*kz*v + kx*s, kz*kz*v + c   ],
    ])


def rotmat_to_axis_angle(R):
    angle = math.acos(max(-1.0, min(1.0, (np.trace(R) - 1.0) / 2.0)))
    if abs(angle) < 1e-12:
        return np.array([0.0, 0.0, 0.0])
    rx = R[2, 1] - R[1, 2]
    ry = R[0, 2] - R[2, 0]
    rz = R[1, 0] - R[0, 1]
    s = math.sqrt(rx*rx + ry*ry + rz*rz)
    if s < 1e-12:
        rx = math.sqrt(max(0.0, (R[0, 0] + 1.0) / 2.0))
        ry = math.sqrt(max(0.0, (R[1, 1] + 1.0) / 2.0))
        rz = math.sqrt(max(0.0, (R[2, 2] + 1.0) / 2.0))
        s = math.sqrt(rx*rx + ry*ry + rz*rz)
        if s < 1e-12:
            return np.array([0.0, 0.0, angle])
    return np.array([rx, ry, rz]) * (angle / s)


def pose_error(T_current, cart_target):
    """6-DOF error [dx,dy,dz, drx,dry,drz]."""
    pos_err = np.array(cart_target[:3]) - T_current[:3, 3]
    R_target = axis_angle_to_rotmat(*cart_target[3:6])
    R_err = R_target @ T_current[:3, :3].T
    ori_err = rotmat_to_axis_angle(R_err)
    return np.concatenate([pos_err, ori_err])


def _newton_step(q, cart_target, damp):
    """Single Newton-Raphson step with SVD fallback."""
    J = ur5_jacobian(q)
    err = pose_error(ur5_forward_kinematics(q), cart_target)

    # Use SVD when damping is low (near convergence) for better accuracy
    if damp < 1e-3:
        try:
            U, s, Vh = np.linalg.svd(J, full_matrices=False)
            s_inv = np.array([1.0 / si if si > 1e-6 else 0.0 for si in s])
            delta = (Vh.T * s_inv) @ (U.T @ err)
            return delta
        except np.linalg.LinAlgError:
            pass

    # Damped least-squares
    JJT = J @ J.T
    lam = damp * np.eye(6)
    try:
        return J.T @ np.linalg.solve(JJT + lam, err)
    except np.linalg.LinAlgError:
        return np.linalg.pinv(J) @ err


def _single_run(cart_target, q_seed, max_iter=200,
                pos_tol=1e-4, ori_tol=1e-3,
                position_only=False):
    """
    Run one Newton-Raphson iteration sequence from a seed.

    If position_only=True, orientation is ignored (useful for tracking
    where we only care about reaching the XYZ target).
    """
    q = np.array(q_seed[:6], dtype=float).copy()
    damp = 0.05

    for _ in range(max_iter):
        T = ur5_forward_kinematics(q)
        err = pose_error(T, cart_target)

        # Relax orientation weight for position-only mode
        if position_only:
            err[3:] *= 0.0   # ignore orientation

        pos_norm = float(np.linalg.norm(err[:3]))
        ori_norm = float(np.linalg.norm(err[3:]))

        if pos_norm < pos_tol and (position_only or ori_norm < ori_tol):
            return [float(v) for v in q]

        delta = _newton_step(q, cart_target, damp)
        q_new = _clip_q(q + delta)

        # Adaptive damping
        T_new = ur5_forward_kinematics(q_new)
        err_new = pose_error(T_new, cart_target)
        if position_only:
            err_new[3:] *= 0.0
        if np.linalg.norm(err_new) < np.linalg.norm(err):
            damp = max(damp * 0.4, 1e-8)
        else:
            damp = min(damp * 3.0, 1.0)

        q = q_new

    # Final relaxed check
    T = ur5_forward_kinematics(q)
    err = pose_error(T, cart_target)
    if position_only:
        err[3:] *= 0.0
    if float(np.linalg.norm(err[:3])) < pos_tol * 10 and \
       (position_only or float(np.linalg.norm(err[3:])) < ori_tol * 10):
        return [float(v) for v in q]
    return None


def ur5_ik(cart_target, q_near, position_only=False):
    """
    UR5 numerical IK with multi-seed fallback.

    Args:
        cart_target: [x, y, z, rx, ry, rz] (UR5 axis-angle).
        q_near: preferred seed [q1..q6].
        position_only: if True, ignore orientation error (use for
                        intermediate tracking waypoints).

    Returns:
        Joint angles [q1..q6] or None if all seeds failed.
    """
    # Primary attempt: use the provided seed
    result = _single_run(cart_target, q_near, position_only=position_only)
    if result is not None:
        return result

    # Fallback: try 4 perturbed seeds near the current configuration
    rng = random.Random(42)  # fixed seed for reproducibility
    for _ in range(4):
        perturbed = [
            q_near[i] + rng.uniform(-0.5, 0.5)
            for i in range(6)
        ]
        result = _single_run(cart_target, perturbed,
                             position_only=position_only)
        if result is not None:
            return result

    # Last resort: try with higher damping and more iterations
    q = np.array(q_near[:6], dtype=float).copy()
    damp = 0.5
    for _ in range(500):
        delta = _newton_step(q, cart_target, damp)
        q = _clip_q(q + delta * 0.5)  # reduced step size
        T = ur5_forward_kinematics(q)
        err = pose_error(T, cart_target)
        if position_only:
            err[3:] *= 0.0
        if float(np.linalg.norm(err[:3])) < 1e-3 and \
           (position_only or float(np.linalg.norm(err[3:])) < 1e-2):
            return [float(v) for v in q]

    return None
