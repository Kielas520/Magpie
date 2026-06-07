import numpy as np
import open3d as o3d


def rotation_from_to(src, dst):
    """Compute a 3x3 rotation matrix that rotates unit vector `src` to `dst`."""
    src = src / np.linalg.norm(src)
    dst = dst / np.linalg.norm(dst)
    v = np.cross(src, dst)
    c = np.dot(src, dst)
    s = np.linalg.norm(v)
    if s < 1e-10:
        return np.eye(3)
    k = v / s
    K = np.array([[0, -k[2], k[1]],
                  [k[2], 0, -k[0]],
                  [-k[1], k[0], 0]])
    R = np.eye(3) + s * K + (1 - c) * np.dot(K, K)
    return R


def compute_table_rotation(depth, camera, depth_scale=1000.0, step=4):
    """RANSAC 拟合桌面平面，返回将桌面法向量对齐到 Z 轴的 3x3 旋转矩阵。

    Args:
        depth: uint16 深度图 (H, W)
        camera: CameraInfo (含 fx, fy, cx, cy, scale)
        depth_scale: depth(m) = depth_raw / depth_scale
        step: 稀疏采样步长

    Returns:
        R: 3x3 rotation matrix (float64), or None if not enough plane points.
    """
    h, w = depth.shape
    ys = np.arange(0, h, step)
    xs = np.arange(0, w, step)
    xv, yv = np.meshgrid(xs, ys)
    xv, yv = xv.ravel(), yv.ravel()
    zv = depth[ys[:, None], xs].ravel() / depth_scale
    valid = (zv > 0.1) & (zv < 3.0)
    xv, yv, zv = xv[valid], yv[valid], zv[valid]
    if len(xv) < 500:
        return None

    fx, fy, cx, cy = camera.fx, camera.fy, camera.cx, camera.cy
    px = (xv - cx) * zv / fx
    py = (yv - cy) * zv / fy
    points = np.stack([px, py, zv], axis=-1)

    pcd = o3d.geometry.PointCloud()
    pcd.points = o3d.utility.Vector3dVector(points.astype(np.float64))
    plane_model, _inliers = pcd.segment_plane(
        distance_threshold=0.02, ransac_n=3, num_iterations=500
    )
    a, b, c, _d = plane_model
    normal = np.array([a, b, c])
    normal = normal / np.linalg.norm(normal)
    if normal[2] < 0:
        normal = -normal

    R = rotation_from_to(normal, np.array([0.0, 0.0, 1.0]))
    return R
