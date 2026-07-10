"""Axis alignment — compute optimal gripper approach axis from object orientation.

Provides:
  quaternion_to_axes       — convert quaternion to 3 orthonormal object axes (world frame)
  compute_approach_axis    — original: search candidate approach directions (preserved)
  compute_approach_axis_v3 — v3: TCP-position-driven approach axis
  ray_bbox_intersection    — ray-AABB intersection for surface distance
  is_on_table              — detect if object is on the table surface
  check_grasp_feasibility  — verify gripper width vs projected object bbox cross-section
  build_grip_pose          — build end-effector grip pose with yaw flip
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


def _quat_multiply(q1, q2):
    """Multiply two quaternions q1 * q2.  Each is array-like (x, y, z, w)."""
    x1, y1, z1, w1 = q1
    x2, y2, z2, w2 = q2
    return (
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
    )


def _quat_angular_distance(q1, q2):
    """Angular distance in radians between two quaternions."""
    dot = abs(q1[0] * q2[0] + q1[1] * q2[1] + q1[2] * q2[2] + q1[3] * q2[3])
    dot = min(1.0, max(-1.0, dot))
    return 2.0 * math.acos(dot)


# ── Original approach axis (preserved for backward compat) ──────────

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

    axes = quaternion_to_axes(orientation)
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


# ── V3: TCP-position-driven approach axis ───────────────────────────

def compute_approach_axis_v3(
    orientation: Quaternion,
    obj_pos: np.ndarray,
    tcp_pos: np.ndarray,
    on_table: bool = False,
    max_tilt_deg: float = 45.0,
) -> tuple:
    """Compute approach axis driven by TCP position relative to object.

    Among 6 object axis directions (±X, ±Y, ±Z), picks the one whose
    opposite direction (approach) best represents the TCP approach line.
    Direction stability comes from TCP position — not frame-to-frame
    quaternion stability.

    Args:
        orientation:   object orientation quaternion.
        obj_pos:       (3,) object centre in base_link.
        tcp_pos:       (3,) TCP position in base_link.
        on_table:      if True, forces the nearest-to-vertical axis.
        max_tilt_deg:  reject approach whose angle from [0,0,-1] exceeds this.

    Returns:
        (approach, axis_idx, sign)
            approach:  (3,) world-frame unit approach vector.
            axis_idx:  int [0,1,2] — chosen object axis index.
            sign:      float ±1.0 — sign of the chosen axis.
    """
    axes = quaternion_to_axes(orientation)            # (3, 3)  rows = obj X/Y/Z
    tcp_to_obj = obj_pos - tcp_pos
    dist = np.linalg.norm(tcp_to_obj)
    if dist < 1e-6:
        tcp_to_obj = np.array([0.0, 0.0, -1.0])
    else:
        tcp_to_obj = tcp_to_obj / dist

    max_cos_tilt = math.cos(math.radians(max_tilt_deg))
    # approach_dir should have a negative Z of at least max_cos_tilt
    # (since approach-dir and [0,0,-1] should have cos(theta) >= max_cos_tilt)

    vertical = np.array([0.0, 0.0, -1.0], dtype=np.float64)
    best_score = -float('inf')
    best_approach: Optional[np.ndarray] = None
    best_axis_idx = 0
    best_sign = 1.0

    for i in range(3):
        obj_axis = axes[i]
        for sign in (+1.0, -1.0):
            axis_dir = obj_axis * sign                                    # object-axis world-vector
            approach = -axis_dir                                          # from object toward TCP
            approach = approach / np.linalg.norm(approach)

            if on_table:
                score = float(np.dot(approach, vertical))                 # prefer most-downward
            else:
                # tilt constraint: approach must be downward enough
                cos_tilt = float(np.dot(approach, vertical))
                if cos_tilt < max_cos_tilt:
                    continue                                              # reject
                align_score = float(np.dot(axis_dir, tcp_to_obj))
                down_score = float(-approach[2])
                score = align_score + 0.2 * down_score

            if score > best_score:
                best_score = score
                best_approach = approach.copy()
                best_axis_idx = i
                best_sign = sign

    if best_approach is None:
        best_approach = np.array([0.0, 0.0, -1.0], dtype=np.float64)
        best_axis_idx = 0
        best_sign = 1.0

    return best_approach / np.linalg.norm(best_approach), best_axis_idx, best_sign


# ── Ray – AABB intersection for bbox surface distance ────────────────

def ray_bbox_intersection(
    tcp_pos: np.ndarray,
    obj_pos: np.ndarray,
    orientation: Quaternion,
    dims,
) -> Optional[tuple]:
    """Compute ray-AABB intersection: TCP → obj_center line hits bbox.

    Args:
        tcp_pos:     (3,) TCP position in world frame.
        obj_pos:     (3,) object centre in world frame.
        orientation: object orientation quaternion.
        dims:        [dx, dy, dz] bbox extents in metres.

    Returns:
        (distance, contact_point_world)  or  None if the ray misses.
        distance = Euclidean distance from tcp_pos to the first hit.
    """
    axes = quaternion_to_axes(orientation)           # R_obj→world  (3,3)
    R_w2o = axes.T                                   # world → object-frame rotation
    dims_a = np.asarray(dims, dtype=np.float64)
    half = dims_a / 2.0

    ray_dir = obj_pos - tcp_pos
    ray_len = np.linalg.norm(ray_dir)
    if ray_len < 1e-9:
        return None
    ray_world = ray_dir / ray_len

    # transform to object-local frame (AABB centred at origin)
    origin_local = R_w2o @ (tcp_pos - obj_pos)
    dir_local = R_w2o @ ray_world

    tmin = -float('inf')
    tmax = float('inf')

    for i in range(3):
        if abs(dir_local[i]) < 1e-10:
            if origin_local[i] < -half[i] or origin_local[i] > half[i]:
                return None                          # parallel & outside
        else:
            t1 = (-half[i] - origin_local[i]) / dir_local[i]
            t2 = ( half[i] - origin_local[i]) / dir_local[i]
            if t1 > t2:
                t1, t2 = t2, t1
            tmin = max(tmin, t1)
            tmax = min(tmax, t2)

    if tmin > tmax or tmax < 0.0:
        return None                                  # no intersection

    t_entry = tmin if tmin >= 0.0 else tmax
    if t_entry < 0.0:
        return None

    contact_local = origin_local + dir_local * t_entry
    contact_world = axes @ contact_local + obj_pos  # back to world frame
    distance = float(t_entry)                        # rotation preserves length

    return (distance, contact_world)


# ── Table detection ─────────────────────────────────────────────────

def is_on_table(obj_pos, dims, table_z: float = 0.0, margin: float = 0.06) -> bool:
    """Check whether the object is sitting on the table surface.

    Args:
        obj_pos:  (3,) or object with .z attribute
        dims:     [dx, dy, dz] bbox extents in metres.
        table_z:  Z height of table surface in base_link.
        margin:   extra safety margin below bbox bottom (m).

    Returns:
        True if the bbox bottom (extended by margin) is at or below table_z.
    """
    try:
        z = float(obj_pos[2])
    except (TypeError, IndexError):
        z = float(obj_pos.z)
    dx, dy, dz = float(dims[0]), float(dims[1]), float(dims[2])
    bbox_bottom = z - dz / 2.0
    return (bbox_bottom - margin) <= table_z


# ── Grasp feasibility ───────────────────────────────────────────────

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

    proj_lens = []
    for i in range(3):
        obj_axis = axes[i]
        cos_angle = abs(np.dot(obj_axis, approach))
        proj = dims[i] * math.sqrt(max(1.0 - cos_angle * cos_angle, 0.0))
        proj_lens.append(proj)

    idx_sorted = np.argsort(proj_lens)
    grasp_idx = idx_sorted[0]
    grasp_width = proj_lens[grasp_idx]
    grasp_axis = axes[grasp_idx]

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


# ── Grip pose builder ───────────────────────────────────────────────

def _quat_from_rotation_matrix(R: np.ndarray) -> tuple:
    """Convert 3×3 rotation matrix to quaternion (x, y, z, w)."""
    tr = float(np.trace(R))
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
    return (float(qx), float(qy), float(qz), float(qw))


def build_grip_pose(approach_axis, grasp_x, obj_position, grip_depth,
                    current_ee_quat: Optional[Quaternion] = None,
                    gripper_axis: int = 0):
    """Build end-effector grip pose with optional yaw-flip selection.

    gripper_axis: which EE axis aligns with grasp_x (0=X, 1=Y, 2=Z).
                  The standard Robotiq 2F-140 uses X (0).

    Args:
        approach_axis:   (3,) world-frame approach unit vector.
        grasp_x:         (3,) world-frame gripper-opening direction (straight line).
        obj_position:    (3,) reference position in base_link.
        grip_depth:      float — along-approach offset from reference (m).
        current_ee_quat: optional current EE quaternion for yaw-flip.
        gripper_axis:    0=X, 1=Y — which EE axis is the gripper opening axis.

    Returns:
        (position: np.ndarray, quat: tuple(x, y, z, w))
    """
    approach = np.asarray(approach_axis, dtype=np.float64)
    approach = approach / np.linalg.norm(approach)
    grasp_dir = np.asarray(grasp_x, dtype=np.float64)
    grasp_dir = grasp_dir / np.linalg.norm(grasp_dir)
    Z_ee = -approach

    if gripper_axis == 0:
        X_ee = grasp_dir
        Y_ee = np.cross(Z_ee, X_ee)
        Y_ee = Y_ee / np.linalg.norm(Y_ee)
        X_ee = np.cross(Y_ee, Z_ee)
        X_ee = X_ee / np.linalg.norm(X_ee)
        flip_axis = Z_ee
    elif gripper_axis == 1:
        Y_ee = grasp_dir
        X_ee = np.cross(Y_ee, Z_ee)
        X_ee = X_ee / np.linalg.norm(X_ee)
        Y_ee = np.cross(Z_ee, X_ee)
        Y_ee = Y_ee / np.linalg.norm(Y_ee)
        flip_axis = Y_ee
    else:
        # gripper_axis == 2: Z is approach, grasp_dir = Z_ee (unusual)
        Z_ee = grasp_dir
        Z_ee = Z_ee / np.linalg.norm(Z_ee)
        Y_ee = np.cross(Z_ee, np.array([0.0, 0.0, 1.0]))
        Y_ee = Y_ee / np.linalg.norm(Y_ee)
        X_ee = np.cross(Y_ee, Z_ee)
        X_ee = X_ee / np.linalg.norm(X_ee)
        flip_axis = Z_ee

    R = np.column_stack([X_ee, Y_ee, Z_ee])
    q = _quat_from_rotation_matrix(R)

    # yaw 180° flip: grasp_dir is a straight line, ± both valid;
    # pick the one closer to current EE orientation.
    if current_ee_quat is not None:
        q_current = (current_ee_quat.x, current_ee_quat.y,
                     current_ee_quat.z, current_ee_quat.w)

        # 180° rotation around the flip axis
        flip_q = (float(flip_axis[0]), float(flip_axis[1]),
                  float(flip_axis[2]), 0.0)           # 180° = (axis, 0) quat
        q_flipped = _quat_multiply(q, flip_q)

        d_orig = _quat_angular_distance(q_current, q)
        d_flip = _quat_angular_distance(q_current, q_flipped)

        if d_flip < d_orig:
            q = q_flipped

    pos = np.asarray(obj_position, dtype=np.float64) + approach * grip_depth
    return pos, q
