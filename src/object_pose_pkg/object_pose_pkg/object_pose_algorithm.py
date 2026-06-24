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

# Pre-allocated buffers reused across get_robust_3d_centroid calls to avoid
# per-frame allocation of small arrays.  Keyed by (h, w) to handle varying ROI
# sizes; in practice the ROI is stable once tracking converges.
_buffer_roi_float: dict[tuple, np.ndarray] = {}
_buffer_smoothed: dict[tuple, np.ndarray] = {}
_buffer_closed: dict[tuple, np.ndarray] = {}
_KERNEL_5x5 = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))


def _get_buf(cache: dict, shape: tuple, dtype: type) -> np.ndarray:
    """Return a pre-allocated buffer, re-allocating only when shape changes."""
    key = (shape[0], shape[1])
    buf = cache.get(key)
    if buf is None or buf.shape[:2] != shape[:2]:
        buf = np.empty(shape, dtype=dtype)
        cache[key] = buf
    return buf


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
    cy_cam: float,
    depth_percentile: float = 10.0,
    debug: bool = False,
) -> tuple[float, float, float] | None:
    """
    针对 2D 跟踪框，采用滤波、形态学闭运算、深度直方图分离，
    并结合图像矩求取真实物理质心与截断均值，输出极其稳定的 3D 坐标。

    所有中间缓冲区预分配并复用，消除每帧的 small-array alloc 抖动。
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

    roi_depth = depth_image[v_min:v_max, u_min:u_max]       # view, no copy
    rh, rw = roi_depth.shape[:2]

    # 统一转换数据类型至米 (m) — 使用预分配缓冲区
    roi_float_shape = (rh, rw)
    if encoding == '16UC1':
        roi_depth_m = _get_buf(_buffer_roi_float, roi_float_shape, np.float32)
        np.multiply(roi_depth, 1.0 / 1000.0, out=roi_depth_m, dtype=np.float32)
    elif encoding == '32FC1':
        roi_depth_m = roi_depth.astype(np.float32)
    else:
        return None

    # ===== 空间域滤波 =====
    roi_depth_smoothed = _get_buf(_buffer_smoothed, roi_float_shape, np.float32)
    cv2.medianBlur(roi_depth_m, 5, dst=roi_depth_smoothed)

    # 基础掩膜：剥离出落在工作距离内的有效像素
    valid_mask_raw = (roi_depth_smoothed >= depth_min) & (roi_depth_smoothed <= depth_max)

    # 统计有效像素，少于阈值直接放弃
    valid_count = int(np.count_nonzero(valid_mask_raw))
    if valid_count < 20:
        return None

    # 形态学闭运算 — 仅当有效像素占比 < 70%（存在大量空洞）时才执行
    fill_ratio = valid_count / (rh * rw)
    if fill_ratio < 0.70:
        valid_mask_8u = valid_mask_raw.view(np.uint8)  # zero-copy bool→uint8
        closed_mask_8u = _get_buf(_buffer_closed, roi_float_shape, np.uint8)
        cv2.morphologyEx(valid_mask_8u, cv2.MORPH_CLOSE, _KERNEL_5x5,
                         dst=closed_mask_8u)
        valid_mask = closed_mask_8u.view(bool)
    else:
        valid_mask = valid_mask_raw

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

    # ===== 图像矩质心与截断均值 =====
    # 直接用 bool mask 计算 moments（OpenCV 接受 bool 输入，内部按 0/1 处理）
    M = cv2.moments(peak_mask.view(np.uint8))

    if M["m00"] > 0:
        u_c = u_min + M["m10"] / M["m00"]
        v_c = v_min + M["m01"] / M["m00"]
    else:
        u_c = cx_box
        v_c = cy_box

    mean_z = float(np.mean(fg_depths))
    median_z = float(np.median(fg_depths))
    z_min = float(np.min(fg_depths))
    z_max = float(np.max(fg_depths))

    depth_percentile = float(np.clip(depth_percentile, 0.0, 100.0))
    if depth_percentile > 0.0:
        z_used = float(np.percentile(fg_depths, depth_percentile))
    else:
        z_used = mean_z

    x_center = (u_c - cx_cam) * z_used / fx
    y_center = (v_c - cy_cam) * z_used / fy

    if debug:
        import sys
        peak_pct = len(fg_depths) / max(1, valid_count) * 100
        peak_info = ", ".join(
            [f"{bin_edges[i]:.3f}-{bin_edges[i+1]:.3f}:{int(hist[i])}" for i in range(len(hist)) if hist[i] >= threshold]
        )
        sys.stderr.write(
            f"[depth-debug] bbox=({cx_box:.0f},{cy_box:.0f}) {box_width:.0f}x{box_height:.0f}  "
            f"shrink={shrink:.2f}  ROI={rw}x{rh}  valid={valid_count}  fill={fill_ratio:.0%}\n"
        )
        sys.stderr.write(
            f"[depth-debug] histogram peaks (>=15%): [{peak_info}]\n"
            f"[depth-debug] target_bin={target_bin_idx}  "
            f"depth_range=[{peak_min:.4f}, {peak_max:.4f}]  "
            f"fg_pixels={len(fg_depths)}/{valid_count}({peak_pct:.0f}%)\n"
            f"[depth-debug] fg_depth: min={z_min:.4f}  p{depth_percentile:.0f}={z_used:.4f}  median={median_z:.4f}  mean={mean_z:.4f}  max={z_max:.4f}\n"
        )

    return x_center, y_center, z_used