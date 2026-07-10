"""Axis alignment — compute optimal gripper approach axis from object orientation.

Provides:
  quaternion_to_axes       — convert quaternion to 3 orthonormal object axes (world frame)
  compute_approach_dir     — compute approach direction from object geometry + TCP position
  ray_bbox_intersection    — ray-AABB intersection for surface distance
  is_on_table              — detect if object is on the table surface
  check_grasp_feasibility  — verify gripper width vs projected object bbox cross-section
  build_grip_pose          — build end-effector grip pose with dual-axis config and yaw flip
"""

import math
from typing import Optional

import numpy as np
from scipy.spatial import ConvexHull as ScipyConvexHull
from geometry_msgs.msg import Quaternion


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


# ── Approach direction (dual-axis architecture) ──────────────────────

def compute_approach_dir(
    orientation: Quaternion,
    obj_pos: np.ndarray,
    tcp_pos: np.ndarray,
    max_tilt_deg: float = 45.0,
) -> tuple:
    """Compute approach direction from object geometry and TCP position.

    Among 6 object axis directions (±X, ±Y, ±Z), picks the one closest to
    world-vertical [0,0,-1]. Direction sign is determined by projecting the
    TCP→obj vector onto the selected axis line — TCP position fixes the sign,
    making it immune to per-frame FP quaternion flips.

    Args:
        orientation:   object orientation quaternion.
        obj_pos:       (3,) object centre in base_link.
        tcp_pos:       (3,) TCP position in base_link.
        max_tilt_deg:  reject axis whose angle from [0,0,-1] exceeds this.

    Returns:
        (approach_dir, selected_axis_idx)
            approach_dir:  (3,) world-frame unit vector pointing toward object.
            selected_axis_idx:  int [0,1,2] — which object axis was selected.
    """
    axes = quaternion_to_axes(orientation)                     # (3,3) rows = obj X/Y/Z
    vertical = np.array([0.0, 0.0, -1.0], dtype=np.float64)
    max_cos_tilt = math.cos(math.radians(max_tilt_deg))

    best_score = -1.0
    best_axis_dir: Optional[np.ndarray] = None
    best_idx = 0

    for i in range(3):
        obj_axis = axes[i]
        for sign in (+1.0, -1.0):
            axis_dir = obj_axis * sign
            cos = float(abs(np.dot(axis_dir, vertical)))
            if cos > best_score:
                best_score = cos
                best_axis_dir = axis_dir.copy()
                best_idx = i

    if best_axis_dir is None or best_score < max_cos_tilt:
        return np.array([0.0, 0.0, -1.0], dtype=np.float64), 0

    tcp_to_obj = obj_pos - tcp_pos
    dist = np.linalg.norm(tcp_to_obj)
    if dist < 1e-6:
        approach_dir = np.array([0.0, 0.0, -1.0], dtype=np.float64)
        return approach_dir, best_idx
    tcp_to_obj = tcp_to_obj / dist

    proj = float(np.dot(tcp_to_obj, best_axis_dir))
    approach_dir = best_axis_dir * (1.0 if proj >= 0 else -1.0)
    approach_dir = approach_dir / np.linalg.norm(approach_dir)

    return approach_dir, best_idx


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


# ── Table-object grasp from bbox convex-hull projection ──────────────

def grasp_from_bbox_projection(orientation, dims, approach_dir):
    """Compute grasp direction from bbox 8-vertex projection onto approach normal plane.

    Projects the 8 vertices of the oriented bbox, computes their convex hull
    in 2D, and returns the grasp direction along the shortest edge margin.

    Args:
        orientation:   object orientation quaternion.
        dims:          [dx, dy, dz] bbox extents in metres.
        approach_dir:  (3,) world-frame unit vector.

    Returns:
        (grasp_line_dir, min_width)
            grasp_line_dir: (3,) world-frame unit vector for gripper opening.
            min_width:      float — shortest edge width of the hull (m).
    """
    axes = quaternion_to_axes(orientation) if isinstance(orientation, Quaternion) else np.asarray(orientation, dtype=np.float64)
    approach = np.asarray(approach_dir, dtype=np.float64)
    approach = approach / np.linalg.norm(approach)
    half = np.asarray(dims, dtype=np.float64) / 2.0

    # generate 8 bbox vertices in world frame (relative to centre)
    verts_3d = []
    for ix in (-1, 1):
        for iy in (-1, 1):
            for iz in (-1, 1):
                v = ix * half[0] * axes[0] + iy * half[1] * axes[1] + iz * half[2] * axes[2]
                verts_3d.append(v)

    # project onto plane ⟂ approach_dir
    proj_3d = [v - np.dot(v, approach) * approach for v in verts_3d]

    # 2D basis for the projection plane
    if abs(approach[0]) < 0.9:
        u = np.cross(approach, np.array([1.0, 0.0, 0.0]))
    else:
        u = np.cross(approach, np.array([0.0, 1.0, 0.0]))
    u = u / np.linalg.norm(u)
    v = np.cross(approach, u)
    v = v / np.linalg.norm(v)

    pts_2d = np.array([[np.dot(p, u), np.dot(p, v)] for p in proj_3d], dtype=np.float64)

    hull = ScipyConvexHull(pts_2d)
    hull_pts = pts_2d[hull.vertices]
    nv = len(hull_pts)

    best_width = float('inf')
    best_dir_2d = None

    for i in range(nv):
        a = hull_pts[i]
        b = hull_pts[(i + 1) % nv]
        edge = b - a
        edge_len = np.linalg.norm(edge)
        if edge_len < 1e-9:
            continue
        edge_dir = edge / edge_len
        edge_normal = np.array([-edge_dir[1], edge_dir[0]], dtype=np.float64)
        max_proj = -float('inf')
        min_proj = float('inf')
        for j in range(nv):
            proj_val = np.dot(hull_pts[j], edge_normal)
            max_proj = max(max_proj, proj_val)
            min_proj = min(min_proj, proj_val)
        width = max_proj - min_proj
        if width < best_width:
            best_width = width
            best_dir_2d = edge_normal / np.linalg.norm(edge_normal)

    if best_dir_2d is None:
        return np.array([1.0, 0.0, 0.0], dtype=np.float64), float('inf')

    grasp_world = best_dir_2d[0] * u + best_dir_2d[1] * v
    grasp_world = grasp_world / np.linalg.norm(grasp_world)

    return grasp_world, best_width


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


def build_grip_pose(approach_dir, grasp_dir, obj_position, approach_offset,
                    approach_axis_idx, gripper_axis,
                    current_ee_quat: Optional[Quaternion] = None):
    """Build end-effector grip pose with dual-axis configuration and yaw-flip.

    Two EE axes are user-assigned, the third is auto-completed via cross
    product under right-hand rule.

    Args:
        approach_dir:      (3,) world-frame unit vector, points toward object.
        grasp_dir:         (3,) world-frame gripper-opening direction (signed
                           unit vector from check_grasp_feasibility).
        obj_position:      (3,) reference position in base_link.
        approach_offset:   float — along-approach offset from reference (m).
        approach_axis_idx: int — EE axis for approach (0=X, 1=Y, 2=Z).
        gripper_axis:      int — EE axis for gripper opening (0=X, 1=Y, 2=Z).
                           Must differ from approach_axis_idx.
        current_ee_quat:   optional current EE quaternion for yaw-flip.

    Returns:
        (position: np.ndarray, quat: tuple(x, y, z, w))
    """
    assert approach_axis_idx != gripper_axis, \
        f"approach_axis_idx({approach_axis_idx}) must differ from gripper_axis({gripper_axis})"

    approach = np.asarray(approach_dir, dtype=np.float64)
    approach = approach / np.linalg.norm(approach)
    grasp = np.asarray(grasp_dir, dtype=np.float64)
    grasp = grasp / np.linalg.norm(grasp)

    # Project grasp_dir onto plane normal to approach_dir
    para = np.dot(grasp, approach) * approach
    grasp_perp = grasp - para
    norm_perp = np.linalg.norm(grasp_perp)
    if norm_perp > 1e-9:
        grasp_perp = grasp_perp / norm_perp
    else:
        if abs(approach[0]) < 0.9:
            grasp_perp = np.cross(approach, np.array([1.0, 0.0, 0.0]))
        else:
            grasp_perp = np.cross(approach, np.array([0.0, 1.0, 0.0]))
        grasp_perp = grasp_perp / np.linalg.norm(grasp_perp)

    ee_axes = [np.zeros(3), np.zeros(3), np.zeros(3)]
    ee_axes[approach_axis_idx] = approach
    ee_axes[gripper_axis] = grasp_perp

    third = 3 - approach_axis_idx - gripper_axis
    # Right-hand rule: cross in forward cyclic order (0,1,2)
    if (approach_axis_idx, gripper_axis) in [(0, 1), (1, 2), (2, 0)]:
        ee_axes[third] = np.cross(ee_axes[approach_axis_idx], ee_axes[gripper_axis])
    else:
        ee_axes[third] = np.cross(ee_axes[gripper_axis], ee_axes[approach_axis_idx])
    ee_axes[third] = ee_axes[third] / np.linalg.norm(ee_axes[third])

    # Re-orthogonalize gripper_axis: gripper = cross(third, approach)
    # following right-hand rule
    if (third, approach_axis_idx) in [(0, 1), (1, 2), (2, 0)]:
        ee_axes[gripper_axis] = np.cross(ee_axes[third], ee_axes[approach_axis_idx])
    else:
        ee_axes[gripper_axis] = np.cross(ee_axes[approach_axis_idx], ee_axes[third])
    ee_axes[gripper_axis] = ee_axes[gripper_axis] / np.linalg.norm(ee_axes[gripper_axis])

    R = np.column_stack(ee_axes)
    q = _quat_from_rotation_matrix(R)

    # yaw 180° flip: grasp_dir line, ± both valid; pick closer to current EE.
    if current_ee_quat is not None:
        q_current = (current_ee_quat.x, current_ee_quat.y,
                     current_ee_quat.z, current_ee_quat.w)
        flip_axis = ee_axes[approach_axis_idx]
        flip_q = (float(flip_axis[0]), float(flip_axis[1]),
                  float(flip_axis[2]), 0.0)
        q_flipped = _quat_multiply(q, flip_q)
        if _quat_angular_distance(q_current, q_flipped) < _quat_angular_distance(q_current, q):
            q = q_flipped

    pos = np.asarray(obj_position, dtype=np.float64) + approach * approach_offset
    return pos, q
