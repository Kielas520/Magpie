from __future__ import annotations

from typing import Any

import numpy as np


def is_valid_depth(depth_m: float, depth_min: float, depth_max: float) -> bool:
    return (
        depth_m is not None
        and depth_m != 0.0
        and float(depth_min) < float(depth_m) < float(depth_max)
    )


def get_depth_in_bbox(
    depth_image: np.ndarray,
    encoding: str,
    cx: float,
    cy: float,
    box_width: float,
    box_height: float,
    depth_min: float,
    depth_max: float,
    roi_shrink: float = 0.4,
    depth_percentile: float = 10.0,
) -> tuple[float, float, float]:
    """在 bbox 底部 1/3 区域取指定分位深度（兼顾前表面与抗噪，适合斜视抓取）。

    Returns:
        (depth_m, u_deproj, v_deproj) — depth_m=0.0 表示提取失败。
        u_deproj/v_deproj 为底部 ROI 中心，用于反投影。
    """
    if depth_image is None or depth_image.size == 0:
        return 0.0, 0.0, 0.0

    depth_img_h, depth_img_w = depth_image.shape[:2]

    # 水平方向：bbox 中心区域的宽度
    shrink = float(np.clip(roi_shrink, 0.05, 1.0))
    roi_w = max(1.0, float(box_width) * shrink)
    roi_h = max(1.0, float(box_height) / 3.0)

    # x 范围：bbox 水平中心
    x0 = float(cx) - roi_w * 0.5
    x_i = max(0, int(round(x0)))
    x_j = min(depth_img_w, int(round(x0 + roi_w)))

    # y 范围：bbox 底部 1/3（图像 y 轴向下，底部 = 大 y）
    half_h = float(box_height) * 0.5
    y_bottom = float(cy) + half_h
    y0 = y_bottom - roi_h
    y_i = max(0, int(round(y0)))
    y_j = min(depth_img_h, int(round(y_bottom)))

    if x_j <= x_i or y_j <= y_i:
        return 0.0, 0.0, 0.0

    roi = depth_image[y_i:y_j, x_i:x_j]
    valid_mask = (roi > 0) & np.isfinite(roi)
    valid = roi[valid_mask]
    if valid.size == 0:
        return 0.0, 0.0, 0.0

    if encoding == "16UC1":
        valid_m = valid.astype(np.float32) * 0.001
    elif encoding == "32FC1":
        valid_m = valid.astype(np.float32)
    else:
        return 0.0, 0.0, 0.0

    depth_m = float(np.percentile(valid_m, float(np.clip(depth_percentile, 0.0, 100.0))))
    if not is_valid_depth(depth_m, depth_min, depth_max):
        return 0.0, 0.0, 0.0

    # 反投影点：底部 ROI 中心
    u_deproj = float(cx)
    v_deproj = y_bottom - roi_h * 0.5
    return depth_m, u_deproj, v_deproj


def deproject_to_3d(
    u: float,
    v: float,
    depth_m: float,
    fx: float,
    fy: float,
    cx: float,
    cy: float,
) -> tuple[float, float, float] | None:
    if depth_m <= 0.0 or fx == 0.0 or fy == 0.0:
        return None

    x = (float(u) - float(cx)) * float(depth_m) / float(fx)
    y = (float(v) - float(cy)) * float(depth_m) / float(fy)
    z = float(depth_m)
    return x, y, z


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
