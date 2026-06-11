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

        # 预计算工作空间的三维边界 (AABB 极值包围盒)
        if self._workspace_enabled:
            xs = [c[0] for c in corners]
            ys = [c[1] for c in corners]
            zs = [c[2] for c in corners]
            self._ws_min = (min(xs), min(ys), min(zs))
            self._ws_max = (max(xs), max(ys), max(zs))
        else:
            self._ws_min = (-float('inf'), -float('inf'), -float('inf'))
            self._ws_max = (float('inf'), float('inf'), float('inf'))

    def z_clamp(self, ee_pose: PoseStamped | None, obj_pos: Point) -> float:
        """返回当前机械臂水平距离下的 Z 轴最低下探硬限位。"""
        # 如果还没获取到末端位姿，默认保持最安全的悬停高度
        if ee_pose is None:
            return self._z_safety

        # 修复点：使用当前末端实际位置 (ee_pose) 计算与物体的水平欧氏距离
        dx = ee_pose.pose.position.x - obj_pos.x
        dy = ee_pose.pose.position.y - obj_pos.y
        xy_dist = math.sqrt(dx * dx + dy * dy)

        if xy_dist > self._release_start:
            return self._z_safety
        if xy_dist < self._release_end:
            return self._z_min_clamp

        t = (xy_dist - self._release_end) / (self._release_start - self._release_end)
        return self._z_min_clamp + t * (self._z_safety - self._z_min_clamp)

    def check_workspace(self, pose: PoseStamped) -> bool:
        """检查目标位姿是否在工作空间安全边界内。"""
        if not self._workspace_enabled:
            return True
        p = pose.pose.position
        return (self._ws_min[0] <= p.x <= self._ws_max[0] and
                self._ws_min[1] <= p.y <= self._ws_max[1] and
                self._ws_min[2] <= p.z <= self._ws_max[2])

    def clamp_to_workspace(self, pose: PoseStamped) -> PoseStamped:
        """强制将越界的目标位姿钳制在工作空间边界内，确保硬件安全。"""
        if not self._workspace_enabled:
            return pose
        
        p = pose.pose.position
        p.x = max(self._ws_min[0], min(self._ws_max[0], p.x))
        p.y = max(self._ws_min[1], min(self._ws_max[1], p.y))
        p.z = max(self._ws_min[2], min(self._ws_max[2], p.z))
        
        # 将修改后的 position 重新赋值回 pose
        pose.pose.position = p
        return pose

    def check_grasp_trigger(self, ee_pose: PoseStamped | None, obj_pos: Point) -> bool:
        """约束圆求交：法兰水平中心与物体中心对比。"""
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