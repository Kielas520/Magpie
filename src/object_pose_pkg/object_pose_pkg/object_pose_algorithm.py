from __future__ import annotations

from typing import Any
import numpy as np
import cv2

def is_valid_depth(depth_m: float, depth_min: float, depth_max: float) -> bool:
    return (
        depth_m is not None
        and depth_m != 0.0
        and float(depth_min) < float(depth_m) < float(depth_max)
    )


def smooth_position(
    current: np.ndarray,
    previous: np.ndarray | None,
    alpha: float,
) -> np.ndarray:
    alpha = float(np.clip(alpha, 0.0, 1.0))
    if previous is None:
        return current
    return alpha * current + (1.0 - alpha) * previous


def update_object_cache(
    object_name: str,
    current_position: np.ndarray,
    now_ns: int,
    alpha: float,
    last_positions: dict[str, np.ndarray],
    last_update_ns: dict[str, int],
) -> np.ndarray:
    previous = last_positions.get(object_name)
    smoothed = smooth_position(current_position, previous, alpha)
    last_positions[object_name] = smoothed
    last_update_ns[object_name] = int(now_ns)
    return smoothed


def prune_timeout(
    object_poses: dict[str, Any],
    last_update_ns: dict[str, int],
    last_positions: dict[str, np.ndarray],
    now_ns: int,
    timeout_ns: int,
) -> list[str]:
    removed: list[str] = []
    for name in list(object_poses.keys()):
        update_ns = last_update_ns.get(name)
        if update_ns is None:
            continue
        if int(now_ns) - int(update_ns) > int(timeout_ns):
            object_poses.pop(name, None)
            last_update_ns.pop(name, None)
            last_positions.pop(name, None)
            removed.append(name)
    return removed


def get_robust_3d_centroid(
    depth_image: np.ndarray,
    encoding: str,
    cx_box: float,
    cy_box: float,
    box_width: float,
    box_height: float,
    depth_min: float,
    depth_max: float,
    roi_shrink: float,
    fx: float,
    fy: float,
    cx_cam: float,
    cy_cam: float
) -> tuple[float, float, float] | None:
    """
    针对 CSRT 等尺度和中心不稳定的跟踪框，采用深度直方图前向峰值提取与批量 3D 质心算法。
    """
    if depth_image is None or depth_image.size == 0:
        return None

    img_h, img_w = depth_image.shape[:2]

    # 1. 计算 ROI 范围，利用 roi_shrink 适度收拢不稳定的边界
    shrink = float(np.clip(roi_shrink, 0.05, 1.0))
    w_roi = int(box_width * shrink)
    h_roi = int(box_height * shrink)

    u_min = max(0, int(cx_box - w_roi / 2))
    u_max = min(img_w - 1, int(cx_box + w_roi / 2))
    v_min = max(0, int(cy_box - h_roi / 2))
    v_max = min(img_h - 1, int(cy_box + h_roi / 2))

    if u_max <= u_min or v_max <= v_min:
        return None

    roi_depth = depth_image[v_min:v_max, u_min:u_max]

    # 统一转换数据类型至米 (m)
    if encoding == '16UC1':
        roi_depth_m = roi_depth.astype(np.float32) / 1000.0
    elif encoding == '32FC1':
        roi_depth_m = roi_depth.astype(np.float32)
    else:
        return None

    # 2. 筛选指定量程内的全局有效深度
    valid_mask = (roi_depth_m >= depth_min) & (roi_depth_m <= depth_max)
    valid_depths = roi_depth_m[valid_mask]

    if len(valid_depths) < 20: 
        return None

    # 3. 建立深度直方图 (步长 0.05m = 5cm)
    bins = np.arange(depth_min, depth_max + 0.05, 0.05)
    hist, bin_edges = np.histogram(valid_depths, bins=bins)

    # 4. 寻找显著的前景峰值
    # 设定阈值：统计区间需包含框内至少 15% 的有效像素
    threshold = len(valid_depths) * 0.15
    valid_peaks_indices = np.where(hist >= threshold)[0]

    if len(valid_peaks_indices) == 0:
        # 若无明显单峰，退回选择像素分布密度最高的区间
        target_bin_idx = int(np.argmax(hist))
    else:
        # 核心：选择满足阈值且距离相机最近（索引最小）的区间
        # 从而在纸巾盒与篮子重叠时，准确将前表面（干扰物）与后表面（目标群）在频域分离
        target_bin_idx = valid_peaks_indices[0]

    peak_min = bin_edges[target_bin_idx]
    peak_max = bin_edges[target_bin_idx + 1]

    # 5. 提取主峰区间内的有效像素坐标
    peak_mask = valid_mask & (roi_depth_m >= peak_min) & (roi_depth_m <= peak_max)
    
    v_grid, u_grid = np.mgrid[v_min:v_max, u_min:u_max]
    fg_u = u_grid[peak_mask]
    fg_v = v_grid[peak_mask]
    fg_depths = roi_depth_m[peak_mask]

    if len(fg_depths) == 0:
        return None

    # 6. 仅对提取出的稳定前景深度求中位数
    median_z = float(np.median(fg_depths))

    # 7. 锚定 Ostrack 提供的精准 2D 中心进行反投影
    # 彻底切断由于点云边缘闪烁导致的 X/Y 轴滑动抖动
    x_center = (cx_box - cx_cam) * median_z / fx
    y_center = (cy_box - cy_cam) * median_z / fy

    return x_center, y_center, median_z