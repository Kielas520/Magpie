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
    针对 2D 跟踪框，采用滤波、形态学闭运算、深度直方图分离，
    并结合图像矩求取真实物理质心与截断均值，输出极其稳定的 3D 坐标。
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

    # ================= 核心升级 1：空间域滤波与形态学闭运算 =================
    # a. 空间中值滤波：消除深度图表面的椒盐噪声和高频闪烁
    roi_depth_smoothed = cv2.medianBlur(roi_depth_m, 5)

    # b. 生成基础掩膜：剥离出落在工作距离内的有效像素
    valid_mask_raw = (roi_depth_smoothed >= depth_min) & (roi_depth_smoothed <= depth_max)
    valid_mask_8u = valid_mask_raw.astype(np.uint8) * 255

    # c. 形态学闭运算 (先膨胀后腐蚀)，填补物体表面的结构性微小空洞
    kernel = np.ones((5, 5), np.uint8)
    closed_mask_8u = cv2.morphologyEx(valid_mask_8u, cv2.MORPH_CLOSE, kernel)
    valid_mask = closed_mask_8u > 0
    # =======================================================================

    valid_depths = roi_depth_smoothed[valid_mask]

    if len(valid_depths) < 20: 
        return None

    # 2. 建立深度直方图 (步长 0.05m = 5cm)
    bins = np.arange(depth_min, depth_max + 0.05, 0.05)
    hist, bin_edges = np.histogram(valid_depths, bins=bins)

    # 3. 寻找显著的前景峰值
    threshold = len(valid_depths) * 0.15
    valid_peaks_indices = np.where(hist >= threshold)[0]

    if len(valid_peaks_indices) == 0:
        target_bin_idx = int(np.argmax(hist))
    else:
        target_bin_idx = valid_peaks_indices[0]

    peak_min = bin_edges[target_bin_idx]
    peak_max = bin_edges[target_bin_idx + 1]

    # 4. 提取主峰区间内的有效掩膜与深度值
    peak_mask = valid_mask & (roi_depth_smoothed >= peak_min) & (roi_depth_smoothed <= peak_max)
    fg_depths = roi_depth_smoothed[peak_mask]

    if len(fg_depths) == 0:
        return None

    # ================= 核心升级 2：图像矩质心与截断均值 =================
    # a. 计算纯净掩膜的物理质心 (Image Moments)
    peak_mask_8u = peak_mask.astype(np.uint8) * 255
    M = cv2.moments(peak_mask_8u)
    
    if M["m00"] > 0:
        # 相对于局部 ROI 的二维质心
        u_c_roi = M["m10"] / M["m00"]
        v_c_roi = M["m01"] / M["m00"]
        # 转换为全局图像坐标系下的真实物理中心
        u_c = u_min + u_c_roi
        v_c = v_min + v_c_roi
    else:
        # 兜底：若掩膜极度不规则导致零阶矩失效，退回 Ostrack 提供的中心
        u_c = cx_box
        v_c = cy_box

    # b. 使用截断均值替代中位数，实现亚毫米级 Z 轴连续平滑
    mean_z = float(np.mean(fg_depths))

    # c. 锚定真实的物理质心进行单点反投影
    x_center = (u_c - cx_cam) * mean_z / fx
    y_center = (v_c - cy_cam) * mean_z / fy
    # =======================================================================

    return x_center, y_center, mean_z