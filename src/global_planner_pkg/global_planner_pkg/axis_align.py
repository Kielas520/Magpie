"""Axis alignment — compute optimal gripper approach axis from object orientation.

Provides:
  quaternion_to_axes      — convert quaternion to 3 orthonormal object axes (world frame)
  compute_approach_axis   — search candidate approach directions, return best world-frame axis
  check_grasp_feasibility — verify gripper width vs projected object bbox cross-section
"""

import math
from typing import Optional

import numpy as np
from geometry_msgs.msg import Quaternion


DEFAULT_CANDIDATES = np.array([
    [0, 0, -1],   # top-down (desktop scenes, highest priority)
    [0, -1, 0],   # front
    [-1, 0, 0],   # left
    [0, 1, 0],    # back
    [1, 0, 0],    # right
], dtype=np.float64)


def quaternion_to_axes(orientation: Quaternion) -> np.ndarray:
    """Convert quaternion to three orthonormal axis vectors.

    Returns (3, 3) array: rows = [x_axis, y_axis, z_axis] in world frame.
    """
    x, y, z, w = orientation.x, orientation.y, orientation.z, orientation.w
    xx, yy, zz = x * x, y * y, z * z
    xy, xz, yz, wx, wy, wz = x * y, x * z, y * z, w * x, w * y, w * z

    return np.array([
        [1.0 - 2.0 * (yy + zz), 2.0 * (xy + wz),       2.0 * (xz - wy)],
        [2.0 * (xy - wz),       1.0 - 2.0 * (xx + zz), 2.0 * (yz + wx)],
        [2.0 * (xz + wy),       2.0 * (yz - wx),       1.0 - 2.0 * (xx + yy)],
    ], dtype=np.float64)


def compute_approach_axis(orientation: Quaternion,
                          candidates: Optional[np.ndarray] = None) -> np.ndarray:
    """Find the best gripper approach axis from candidate directions.

    For each candidate world direction, searches among the three object-local
    axes (± directions) for the closest match.  Returns the winner as a
    unit vector in the world frame.

    Args:
        orientation:  object orientation quaternion.
        candidates:   (N, 3) world-frame candidate directions.
                      Defaults to DEFAULT_CANDIDATES.

    Returns:
        (3,) world-frame unit vector — the axis along which the gripper
        should descend.
    """
    if candidates is None:
        candidates = DEFAULT_CANDIDATES

    axes = quaternion_to_axes(orientation)           # (3, 3)
    best_score = -1.0
    best_axis: np.ndarray = np.array([0.0, 0.0, -1.0])

    for cand in candidates:
        cand = np.asarray(cand, dtype=np.float64)
        for i in range(3):
            obj_axis = axes[i]
            sim = max(abs(np.dot(obj_axis, cand)),
                      abs(np.dot(-obj_axis, cand)))
            if sim > best_score:
                best_score = sim
                sign = 1.0 if np.dot(obj_axis, cand) >= 0 else -1.0
                best_axis = obj_axis * sign

    return best_axis / np.linalg.norm(best_axis)


def check_grasp_feasibility(axes_or_quat, dims, approach_axis, gripper_width):
    """Check whether the gripper can span the object's cross-section.

    Projects the three object axes (weighted by `dims`) onto the plane
    orthogonal to `approach_axis`.  The smallest 2D edge of the resulting
    rectangle must be ≤ `gripper_width`.

    Args:
        axes_or_quat:  (3,3) rotation matrix *or* Quaternion message.
        dims:          [dx, dy, dz] in metres — object bounding-box extents.
        approach_axis: (3,) world-frame unit vector.
        gripper_width: float — maximum gripper opening (m).

    Returns:
        (feasible: bool, grasp_x_axis: np.ndarray or None, reason: str)
    """
    if isinstance(axes_or_quat, Quaternion):
        axes = quaternion_to_axes(axes_or_quat)
    else:
        axes = np.asarray(axes_or_quat, dtype=np.float64)

    approach = np.asarray(approach_axis, dtype=np.float64)
    approach /= np.linalg.norm(approach)

    # orthogonal projection of each object axis onto the approach plane
    proj_lens = []
    for i in range(3):
        obj_axis = axes[i]
        cos_angle = abs(np.dot(obj_axis, approach))
        proj = dims[i] * math.sqrt(max(1.0 - cos_angle * cos_angle, 0.0))
        proj_lens.append(proj)

    # find the shortest *feasible* edge — one whose projection is non-zero
    idx_sorted = np.argsort(proj_lens)
    grasp_idx = idx_sorted[0]
    grasp_width = proj_lens[grasp_idx]
    grasp_axis = axes[grasp_idx]

    # if shortest axis projection vanished (|| to approach), try next
    for i in range(3):
        gi = idx_sorted[i]
        if proj_lens[gi] < 1e-9:
            continue
        grasp_idx = gi
        grasp_width = proj_lens[gi]
        grasp_axis = axes[gi]
        break
    else:
        return (False, None, "all axes parallel to approach, cannot grasp")

    if grasp_width > gripper_width:
        return (False, None,
                f"cross-section {proj_lens[idx_sorted[0]]:.3f}m×{proj_lens[idx_sorted[1]]:.3f}m, "
                f"min edge {grasp_width:.3f}m > gripper {gripper_width:.3f}m")

    grasp_x = grasp_axis - np.dot(grasp_axis, approach) * approach
    grasp_x /= np.linalg.norm(grasp_x)

    return (True, grasp_x,
            f"cross-section {proj_lens[idx_sorted[0]]:.3f}m×{proj_lens[idx_sorted[1]]:.3f}m, "
            f"grasp along edge {grasp_width:.3f}m")


def build_grip_pose(approach_axis, grasp_x, obj_position, grip_depth):
    """Build end-effector grip pose.

    Args:
        approach_axis:  (3,) world-frame approach unit vector.
        grasp_x:         (3,) world-frame gripper-opening direction.
        obj_position:    (3,) object centre in base_link.
        grip_depth:      float — descent distance along approach_axis (m).

    Returns:
        (position: np.ndarray, quat: tuple(x,y,z,w))
    """
    Z_ee = -np.asarray(approach_axis, dtype=np.float64)
    Z_ee /= np.linalg.norm(Z_ee)
    X_ee = np.asarray(grasp_x, dtype=np.float64)
    X_ee /= np.linalg.norm(X_ee)
    Y_ee = np.cross(Z_ee, X_ee)
    Y_ee /= np.linalg.norm(Y_ee)
    X_ee = np.cross(Y_ee, Z_ee)
    X_ee /= np.linalg.norm(X_ee)

    R = np.column_stack([X_ee, Y_ee, Z_ee])
    tr = float(np.trace(R))

    approach = np.asarray(approach_axis, dtype=np.float64)

    if tr > 0.0:
        S = math.sqrt(tr + 1.0) * 2.0
        qw = 0.25 * S
        qx = (R[2, 1] - R[1, 2]) / S
        qy = (R[0, 2] - R[2, 0]) / S
        qz = (R[1, 0] - R[0, 1]) / S
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        S = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2.0
        qw = (R[2, 1] - R[1, 2]) / S
        qx = 0.25 * S
        qy = (R[0, 1] + R[1, 0]) / S
        qz = (R[0, 2] + R[2, 0]) / S
    elif R[1, 1] > R[2, 2]:
        S = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2.0
        qw = (R[0, 2] - R[2, 0]) / S
        qx = (R[0, 1] + R[1, 0]) / S
        qy = 0.25 * S
        qz = (R[1, 2] + R[2, 1]) / S
    else:
        S = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2.0
        qw = (R[1, 0] - R[0, 1]) / S
        qx = (R[0, 2] + R[2, 0]) / S
        qy = (R[1, 2] + R[2, 1]) / S
        qz = 0.25 * S
    n = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if n > 0.0:
        qx, qy, qz, qw = qx / n, qy / n, qz / n, qw / n

    pos = np.asarray(obj_position, dtype=np.float64) + approach * grip_depth
    return pos, (float(qx), float(qy), float(qz), float(qw))
