"""Axis alignment — compute minimum-rotation-cost alignment axis from object pose."""

import math
from geometry_msgs.msg import Quaternion


def quaternion_to_axes(orientation: Quaternion) -> list[list[float]]:
    """Convert quaternion to three orthonormal axis vectors.

    Returns [x_axis, y_axis, z_axis] in base_link frame.
    """
    x, y, z, w = orientation.x, orientation.y, orientation.z, orientation.w
    xx, yy, zz = x * x, y * y, z * z
    xy, xz, yz, wx, wy, wz = x * y, x * z, y * z, w * x, w * y, w * z

    x_axis = [1.0 - 2.0 * (yy + zz), 2.0 * (xy + wz), 2.0 * (xz - wy)]
    y_axis = [2.0 * (xy - wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz + wx)]
    z_axis = [2.0 * (xz + wy), 2.0 * (yz - wx), 1.0 - 2.0 * (xx + yy)]

    return [x_axis, y_axis, z_axis]


def rotation_cost_to_align(axis: list[float], target_direction: list[float]) -> float:
    """Compute angle (rad) between two vectors. 0 = already aligned."""
    dot = max(-1.0, min(1.0, axis[0] * target_direction[0] +
                         axis[1] * target_direction[1] +
                         axis[2] * target_direction[2]))
    return math.acos(abs(dot))


def best_alignment_axis(orientation: Quaternion) -> int:
    """Return index (0=x, 1=y, 2=z) of the axis with minimal rotation cost
    to align with the world Z-down direction (gripper approach vector).

    World Z-down = [0, 0, -1].
    """
    axes = quaternion_to_axes(orientation)
    world_z_down = [0.0, 0.0, -1.0]
    costs = [rotation_cost_to_align(a, world_z_down) for a in axes]
    return costs.index(min(costs))
