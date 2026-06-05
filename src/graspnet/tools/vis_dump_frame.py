#!/usr/bin/env python3
"""Visualize one dumped GraspNet frame and print top pose."""

import argparse
import os
import numpy as np
import open3d as o3d

from graspnetAPI import GraspGroup
from graspnetAPI.utils.utils import generate_scene_pointcloud


def normalize_scene(scene_arg: str) -> str:
    if scene_arg.startswith("scene_"):
        return scene_arg
    scene_id = int(scene_arg)
    return f"scene_{scene_id:04d}"


def build_dump_path(dump_dir: str, scene_name: str, camera: str, frame_id: int) -> str:
    return os.path.join(dump_dir, scene_name, camera, f"{frame_id:04d}.npy")


def print_top_grasp_info(gg: GraspGroup) -> None:
    if len(gg) == 0:
        print("[WARN] No grasp remains after filtering.")
        return
    top = gg[0]
    print("[INFO] Top-1 grasp:")
    print(f"  score: {top.score:.6f}")
    print(f"  width/height/depth: {top.width:.6f}, {top.height:.6f}, {top.depth:.6f}")
    print(f"  translation (x,y,z): {top.translation}")
    print("  rotation matrix:")
    print(np.array2string(top.rotation_matrix, precision=6, suppress_small=False))
    print(f"  object_id: {top.object_id}")


def main() -> None:
    parser = argparse.ArgumentParser(description="Visualize one frame from test.py dump outputs.")
    parser.add_argument("--dataset_root", required=True, help="GraspNet dataset root (contains scenes/).")
    parser.add_argument("--dump_dir", required=True, help="Dump dir passed to test.py.")
    parser.add_argument("--scene", required=True, help="Scene id, e.g. 100 or scene_0100.")
    parser.add_argument("--camera", default="realsense", choices=["realsense", "kinect"], help="Camera type.")
    parser.add_argument("--frame", type=int, default=0, help="Frame id in [0, 255].")
    parser.add_argument("--topk", type=int, default=50, help="Top K grasps to display.")
    parser.add_argument("--skip_nms", action="store_true", help="Skip grasp NMS before visualization.")
    parser.add_argument("--align", action="store_true", help="Use table-aligned cloud in visualization.")
    parser.add_argument("--no_vis", action="store_true", help="Print pose only, do not open Open3D window.")
    args = parser.parse_args()

    if args.frame < 0 or args.frame > 255:
        raise ValueError("--frame must be in [0, 255].")
    if args.topk <= 0:
        raise ValueError("--topk must be > 0.")

    scene_name = normalize_scene(args.scene)
    dump_path = build_dump_path(args.dump_dir, scene_name, args.camera, args.frame)

    if not os.path.exists(dump_path):
        raise FileNotFoundError(f"Dump file not found: {dump_path}")

    print(f"[INFO] Loading dump file: {dump_path}")
    gg = GraspGroup(dump_path)
    if not args.skip_nms:
        gg = gg.nms()
    gg.sort_by_score()
    gg = gg[: min(args.topk, len(gg))]
    print(f"[INFO] Number of grasps to show: {len(gg)}")
    print_top_grasp_info(gg)

    if args.no_vis:
        return

    print("[INFO] Loading scene point cloud...")
    cloud = generate_scene_pointcloud(
        args.dataset_root, scene_name, args.frame, align=args.align, camera=args.camera
    )
    grippers = gg.to_open3d_geometry_list()
    o3d.visualization.draw_geometries([cloud, *grippers])


if __name__ == "__main__":
    main()
