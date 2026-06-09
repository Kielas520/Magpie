"""Constraints: workspace, Z dynamic, constraint circle."""

import math
from geometry_msgs.msg import PoseStamped, Point


class Constraint:
    def __init__(self, corners: list[list[float]], z_safety: float,
                 z_min_clamp: float, release_start: float, release_end: float,
                 circle_radius: float):
        self._corners = corners
        self._z_safety = z_safety
        self._z_min_clamp = z_min_clamp
        self._release_start = release_start
        self._release_end = release_end
        self._circle_radius = circle_radius
        self._workspace_enabled = not all(
            all(abs(v) < 1e-6 for v in c) for c in corners)

    def z_clamp(self, target: PoseStamped, obj_pos: Point, ee_z: float | None) -> float:
        """Return Z-min clamp for the current XY distance to object."""
        dx = target.pose.position.x - obj_pos.x
        dy = target.pose.position.y - obj_pos.y
        xy_dist = math.sqrt(dx * dx + dy * dy)

        if xy_dist > self._release_start:
            return self._z_safety
        if xy_dist < self._release_end:
            return self._z_min_clamp

        t = (xy_dist - self._release_end) / (self._release_start - self._release_end)
        return self._z_min_clamp + t * (self._z_safety - self._z_min_clamp)

    def check_workspace(self, pose: PoseStamped) -> bool:
        """Check if pose is inside workspace convex hull. Returns True if OK."""
        if not self._workspace_enabled:
            return True
        # TODO: 8-corner convex hull containment check
        return True

    def check_grasp_trigger(self, ee_pose: PoseStamped | None, obj_pos: Point) -> bool:
        """Constraint circle intersection: flange center circle vs object center."""
        if ee_pose is None:
            return False
        dx = ee_pose.pose.position.x - obj_pos.x
        dy = ee_pose.pose.position.y - obj_pos.y
        return (dx * dx + dy * dy) < (self._circle_radius * self._circle_radius)

    def check_gohome_arrived(self, ee_pose: PoseStamped | None,
                              gohome: list[float], threshold: float = 0.01) -> bool:
        if ee_pose is None:
            return False
        dx = ee_pose.pose.position.x - gohome[0]
        dy = ee_pose.pose.position.y - gohome[1]
        dz = ee_pose.pose.position.z - gohome[2]
        return (dx * dx + dy * dy + dz * dz) < (threshold * threshold)
