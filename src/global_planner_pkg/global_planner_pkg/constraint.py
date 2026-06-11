"""Constraints: workspace, Z dynamic, constraint circle."""

import math
import numpy as np
from scipy.spatial import ConvexHull
from geometry_msgs.msg import PoseStamped, Point

class Constraint:
    def __init__(self, corners: list[list[float]], z_safety: float,
                 z_min_clamp: float, release_start: float, release_end: float,
                 circle_radius: float, track_circle_radius: float):
        self._corners = corners
        self._z_safety = z_safety
        self._z_min_clamp = z_min_clamp
        self._release_start = release_start
        self._release_end = release_end
        self._circle_radius = circle_radius
        self._track_circle_radius = track_circle_radius
        self._workspace_enabled = not all(
            all(abs(v) < 1e-6 for v in c) for c in corners)

        # ── 真正的 3D 凸包计算 ──
        if self._workspace_enabled:
            # 生成 8 个顶点的凸包方程 (每行是 [nx, ny, nz, d])
            # 对于平面内的一点 p，必定满足：nx*x + ny*y + nz*z + d <= 0
            pts = np.array(corners)
            self._hull = ConvexHull(pts)
            self._hull_eqs = self._hull.equations
        else:
            self._hull_eqs = None

    def check_workspace(self, pose: PoseStamped) -> bool:
        """精准检查位姿是否在青色倾斜多面体内部。"""
        if not self._workspace_enabled or self._hull_eqs is None:
            return True
            
        p = pose.pose.position
        pt = np.array([p.x, p.y, p.z])
        
        # 批量计算该点到所有面的距离
        # 只要对所有面都满足 dot(normal, pt) + d <= 1e-4，即在内部
        distances = np.dot(self._hull_eqs[:, :3], pt) + self._hull_eqs[:, 3]
        return np.all(distances <= 1e-4)

    def clamp_to_workspace(self, target_pose: PoseStamped, current_ee: PoseStamped = None) -> PoseStamped:
        """
        射线求交钳制法：如果目标点在青色线框外，
        计算当前点到目标点的射线与青色表面的精确交点，强制停在表面上。
        """
        if not self._workspace_enabled or self._hull_eqs is None:
            return target_pose

        # 如果目标点本身就在里面，直接放行
        if self.check_workspace(target_pose):
            return target_pose

        # 如果没有当前位姿作为射线的起点，只能做粗暴的原地拒接
        if current_ee is None:
            return target_pose

        p0 = np.array([current_ee.pose.position.x, 
                       current_ee.pose.position.y, 
                       current_ee.pose.position.z])
        p1 = np.array([target_pose.pose.position.x, 
                       target_pose.pose.position.y, 
                       target_pose.pose.position.z])
        
        direction = p1 - p0
        t_min = 1.0  # 默认比例为 1 (即完全到达 p1)

        # 遍历多面体的每一个面，寻找射线的交点比例 t
        for eq in self._hull_eqs:
            normal = eq[:3]
            d = eq[3]
            
            denom = np.dot(normal, direction)
            # 如果 denom > 0，说明射线正朝着穿出该面的方向移动
            if denom > 1e-6:
                # 计算射线起点到该平面的距离比例 t
                # normal * (p0 + t * dir) + d = 0 => t = -(normal*p0 + d) / (normal*dir)
                t = -(np.dot(normal, p0) + d) / denom
                
                # 我们只关心 0 到 1 之间的交点（即在当前点 and 目标点线段之间）
                if 0 <= t < t_min:
                    t_min = t
        
        # 为了防止浮点误差导致贴在面上时依然被判定在外，稍微往回缩一点点 (如 0.999)
        t_safe = max(0.0, t_min * 0.999)
        
        # 计算钳制后的安全点
        safe_pt = p0 + t_safe * direction
        
        # ── 关键修复：绝对不原地篡改传入的 target_pose 对象，防止 50Hz 循环内由于引用传递引发 target 反复漂移和 chattering ──
        res_pose = PoseStamped()
        res_pose.header = target_pose.header
        res_pose.pose.position.x = safe_pt[0]
        res_pose.pose.position.y = safe_pt[1]
        res_pose.pose.position.z = safe_pt[2]
        res_pose.pose.orientation = target_pose.pose.orientation
        
        return res_pose
    
    def z_clamp(self, ee_pose: PoseStamped | None, obj_pos: Point) -> float:
        """返回当前机械臂水平距离下的 Z 轴最低下探硬限位。"""
        # 如果还没获取到末端位姿，默认保持最安全的悬停高度
        if ee_pose is None:
            return self._z_safety

        # 使用当前末端实际位置 (ee_pose) 计算与物体的水平欧氏距离
        dx = ee_pose.pose.position.x - obj_pos.x
        dy = ee_pose.pose.position.y - obj_pos.y
        xy_dist = math.sqrt(dx * dx + dy * dy)

        if xy_dist > self._release_start:
            return self._z_safety
        if xy_dist < self._release_end:
            return self._z_min_clamp

        t = (xy_dist - self._release_end) / (self._release_start - self._release_end)
        return self._z_min_clamp + t * (self._z_safety - self._z_min_clamp)

    def check_grasp_trigger(self, ee_pose: PoseStamped | None, obj_pos: Point) -> bool:
        """约束圆求交：法兰水平中心与物体中心对比 (纯 2D XY 平面距离)。"""
        if ee_pose is None:
            return False
        dx = ee_pose.pose.position.x - obj_pos.x
        dy = ee_pose.pose.position.y - obj_pos.y
        return (dx * dx + dy * dy) < (self._circle_radius * self._circle_radius)

    def check_track_trigger(self, ee_pose: PoseStamped | None, obj_pos: Point) -> bool:
        """跟踪对准判定：法兰水平中心与物体中心对比 (纯 2D XY 平面距离)。"""
        if ee_pose is None:
            return False
        dx = ee_pose.pose.position.x - obj_pos.x
        dy = ee_pose.pose.position.y - obj_pos.y
        return (dx * dx + dy * dy) < (self._track_circle_radius * self._track_circle_radius)

    def check_gohome_arrived(self, ee_pose: PoseStamped | None,
                              gohome: list[float], threshold: float = 0.01) -> bool:
        if ee_pose is None:
            return False
        dx = ee_pose.pose.position.x - gohome[0]
        dy = ee_pose.pose.position.y - gohome[1]
        dz = ee_pose.pose.position.z - gohome[2]
        return (dx * dx + dy * dy + dz * dz) < (threshold * threshold)