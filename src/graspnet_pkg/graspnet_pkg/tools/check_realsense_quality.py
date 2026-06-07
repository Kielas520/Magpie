#!/usr/bin/env python3
"""Check D435 RGB/Depth stream and point cloud quality quickly."""

import argparse
import os
import sys
import time

import numpy as np

try:
    import pyrealsense2 a新说明文档，现在出现的问题的是，open3d显示的画面的边边上出现了很多不应该的抓取框
    raise ImportError("pyrealsense2 is required. Please install it in current environment.") from exc

ROOT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.append(os.path.join(ROOT_DIR, "utils"))
from data_utils import CameraInfo, create_point_cloud_from_depth_image


def parse_args():
    parser = argparse.ArgumentParser(
        description="Display/check raw D435 RGB-Depth and point cloud quality."
    )
    parser.add_argument("--serial", default="420122070678", help="RealSense serial number")
    parser.add_argument("--width", type=int, default=640, help="Stream width")
    parser.add_argument("--height", type=int, default=480, help="Stream height")
    parser.add_argument("--fps", type=int, default=30, help="Stream FPS")
    parser.add_argument("--aligned", action="store_true", help="Align depth to color before quality check")
    parser.add_argument("--roi", default="", help="ROI for quality stats: x1,y1,x2,y2")
    parser.add_argument("--depth_min", type=float, default=0.15, help="Min valid depth in meters")
    parser.add_argument("--depth_max", type=float, default=1.20, help="Max valid depth in meters")
    parser.add_argument("--show", action="store_true", help="Show RGB/Depth images via matplotlib")
    parser.add_argument("--show_pointcloud", action="store_true", help="Show point cloud via Open3D")
    parser.add_argument("--save_dir", default="", help="Optional folder to save rgb/depth/pointcloud")
    return parser.parse_args()


def parse_roi(roi_str, w, h):
    if not roi_str:
        return 0, 0, w, h
    vals = [int(v.strip()) for v in roi_str.split(",")]
    if len(vals) != 4:
        raise ValueError("--roi must be x1,y1,x2,y2")
    x1, y1, x2, y2 = vals
    x1 = max(0, min(x1, w - 1))
    x2 = max(1, min(x2, w))
    y1 = max(0, min(y1, h - 1))
    y2 = max(1, min(y2, h))
    if x1 >= x2 or y1 >= y2:
        raise ValueError("Invalid ROI range after clipping.")
    return x1, y1, x2, y2


def capture_once(cfg):
    pipe = rs.pipeline()
    rs_cfg = rs.config()
    rs_cfg.enable_device(cfg.serial)
    rs_cfg.enable_stream(rs.stream.depth, cfg.width, cfg.height, rs.format.z16, cfg.fps)
    rs_cfg.enable_stream(rs.stream.color, cfg.width, cfg.height, rs.format.bgr8, cfg.fps)

    align = rs.align(rs.stream.color) if cfg.aligned else None
    profile = pipe.start(rs_cfg)
    depth_scale = profile.get_device().first_depth_sensor().get_depth_scale()
    if depth_scale <= 0:
        pipe.stop()
        raise RuntimeError("Invalid depth scale from RealSense.")

    last_err = None
    depth_frame, color_frame = None, None
    for _ in range(20):
        try:
            frames = pipe.wait_for_frames(timeout_ms=5000)
            if align is not None:
                frames = align.process(frames)
            depth_frame = frames.get_depth_frame()
            color_frame = frames.get_color_frame()
            if depth_frame and color_frame:
                break
        except Exception as exc:  # noqa: BLE001
            last_err = exc

    if not depth_frame or not color_frame:
        pipe.stop()
        raise RuntimeError(f"Failed to get RGB/Depth frames: {last_err}")

    depth_raw = np.asanyarray(depth_frame.get_data())
    color_bgr = np.asanyarray(color_frame.get_data())
    color_rgb = color_bgr[:, :, ::-1]

    intr = color_frame.profile.as_video_stream_profile().intrinsics
    camera = CameraInfo(
        intr.width,
        intr.height,
        intr.fx,
        intr.fy,
        intr.ppx,
        intr.ppy,
        1.0 / depth_scale,
    )
    pipe.stop()
    return color_rgb, depth_raw, camera


def quality_report(color_rgb, depth_raw, camera, cfg):
    h, w = depth_raw.shape
    x1, y1, x2, y2 = parse_roi(cfg.roi, w, h)

    depth_m = depth_raw.astype(np.float32) / camera.scale
    roi_depth = depth_m[y1:y2, x1:x2]
    roi_color = color_rgb[y1:y2, x1:x2]

    valid = (roi_depth > cfg.depth_min) & (roi_depth < cfg.depth_max)
    valid_ratio = float(valid.mean())
    valid_count = int(valid.sum())
    total_count = int(valid.size)

    print("[INFO] --- D435 quality report ---")
    print(f"[INFO] resolution: {w}x{h}, roi: ({x1},{y1})-({x2},{y2})")
    print(f"[INFO] depth range used (m): [{cfg.depth_min:.3f}, {cfg.depth_max:.3f}]")
    print(f"[INFO] valid depth ratio: {valid_ratio:.4f} ({valid_count}/{total_count})")

    if valid_count > 0:
        d = roi_depth[valid]
        print(
            "[INFO] depth stats (m): min={:.3f}, p5={:.3f}, median={:.3f}, p95={:.3f}, max={:.3f}".format(
                float(np.min(d)),
                float(np.percentile(d, 5)),
                float(np.median(d)),
                float(np.percentile(d, 95)),
                float(np.max(d)),
            )
        )

        cloud = create_point_cloud_from_depth_image(depth_raw, camera, organized=True)
        roi_cloud = cloud[y1:y2, x1:x2]
        pts = roi_cloud[valid]
        xyz_min = pts.min(axis=0)
        xyz_max = pts.max(axis=0)
        xyz_span = xyz_max - xyz_min
        print(f"[INFO] point count in roi: {len(pts)}")
        print(f"[INFO] xyz min: {xyz_min}")
        print(f"[INFO] xyz max: {xyz_max}")
        print(f"[INFO] xyz span: {xyz_span}")
    else:
        cloud = create_point_cloud_from_depth_image(depth_raw, camera, organized=True)
        pts = np.zeros((0, 3), dtype=np.float32)
        print("[WARN] No valid depth in ROI. Check light/material/distance.")

    return roi_color, roi_depth, valid, pts


def maybe_show(rgb, depth, valid, pts, cfg):
    if cfg.show:
        try:
            import matplotlib.pyplot as plt

            masked_depth = depth.copy()
            masked_depth[~valid] = 0.0
            fig, axes = plt.subplots(1, 2, figsize=(12, 5))
            axes[0].imshow(rgb)
            axes[0].set_title("RGB (ROI)")
            axes[0].axis("off")
            im = axes[1].imshow(masked_depth, cmap="turbo")
            axes[1].set_title("Depth (m, ROI + valid mask)")
            axes[1].axis("off")
            fig.colorbar(im, ax=axes[1], fraction=0.046, pad=0.04)
            plt.tight_layout()
            plt.show()
        except Exception as exc:  # noqa: BLE001
            print(f"[WARN] matplotlib show failed: {exc}")

    if cfg.show_pointcloud:
        try:
            import open3d as o3d

            if len(pts) == 0:
                print("[WARN] No valid points for pointcloud visualization.")
                return
            pcd = o3d.geometry.PointCloud()
            pcd.points = o3d.utility.Vector3dVector(pts.astype(np.float32))
            o3d.visualization.draw_geometries([pcd])
        except Exception as exc:  # noqa: BLE001
            print(f"[WARN] Open3D point cloud show failed: {exc}")


def maybe_save(rgb, depth, pts, cfg):
    if not cfg.save_dir:
        return
    os.makedirs(cfg.save_dir, exist_ok=True)

    np.save(os.path.join(cfg.save_dir, "depth_m.npy"), depth.astype(np.float32))
    np.save(os.path.join(cfg.save_dir, "rgb.npy"), rgb.astype(np.uint8))
    np.save(os.path.join(cfg.save_dir, "points.npy"), pts.astype(np.float32))
    print(f"[INFO] Saved quality artifacts to: {cfg.save_dir}")


def main():
    cfg = parse_args()
    t0 = time.time()
    rgb, depth_raw, camera = capture_once(cfg)
    roi_rgb, roi_depth, valid, pts = quality_report(rgb, depth_raw, camera, cfg)
    maybe_show(roi_rgb, roi_depth, valid, pts, cfg)
    maybe_save(roi_rgb, roi_depth, pts, cfg)
    print(f"[INFO] finished in {time.time() - t0:.3f}s")


if __name__ == "__main__":
    main()
