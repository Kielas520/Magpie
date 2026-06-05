"""Run GraspNet demo from a live Intel RealSense D435 frame."""

import argparse
import os
import sys
import time

import numpy as np
import open3d as o3d
import torch
from graspnetAPI import GraspGroup

ROOT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.append(os.path.join(ROOT_DIR, "models"))
sys.path.append(os.path.join(ROOT_DIR, "dataset"))
sys.path.append(os.path.join(ROOT_DIR, "utils"))

from graspnet import GraspNet, pred_decode
from collision_detector import ModelFreeCollisionDetector
from data_utils import CameraInfo, create_point_cloud_from_depth_image


def hardware_reset_device(rs, serial, wait_seconds=3.0):
    """尝试对指定序列号设备做一次硬件重置。"""
    try:
        ctx = rs.context()
        for dev in ctx.query_devices():
            sn = dev.get_info(rs.camera_info.serial_number)
            if sn == serial:
                print(f"[WARN] Hardware reset D435: {serial}")
                dev.hardware_reset()
                time.sleep(wait_seconds)
                return True
    except Exception as exc:  # noqa: BLE001
        print(f"[WARN] Hardware reset failed: {exc}")
    return False


def parse_args():
    parser = argparse.ArgumentParser()
    parser.add_argument("--checkpoint_path", required=True, help="Model checkpoint path")
    parser.add_argument("--serial", default="420122070678", help="RealSense serial number")
    parser.add_argument("--width", type=int, default=1280, help="Color/Depth width")
    parser.add_argument("--height", type=int, default=720, help="Color/Depth height")
    parser.add_argument("--fps", type=int, default=30, help="Camera FPS")
    parser.add_argument("--num_point", type=int, default=20000, help="Point Number")
    parser.add_argument("--num_view", type=int, default=300, help="View Number")
    parser.add_argument("--collision_thresh", type=float, default=0.02, help="Collision threshold; set 0 to disable")
    parser.add_argument("--voxel_size", type=float, default=0.01, help="Voxel size for collision detection")
    parser.add_argument("--topk", type=int, default=50, help="Top K grasps for visualization")
    parser.add_argument("--no_highlight_top1", action="store_true", help="可视化时不高亮Top-1抓取框")
    parser.add_argument("--roi", default="", help="Workspace ROI in pixels: x1,y1,x2,y2 (optional)")
    parser.add_argument("--save_npy", default="", help="Optional output path to save dump-like npy")
    parser.add_argument("--dump_dir", default="", help="Optional dump dir; saves as scene_live/realsense/xxxx.npy")
    parser.add_argument("--frame_id", type=int, default=0, help="Frame id for dump_dir naming")
    parser.add_argument("--no_vis", action="store_true", help="Do not open Open3D window")
    return parser.parse_args()


def get_net(cfgs):
    net = GraspNet(
        input_feature_dim=0,
        num_view=cfgs.num_view,
        num_angle=12,
        num_depth=4,
        cylinder_radius=0.05,
        hmin=-0.02,
        hmax_list=[0.01, 0.02, 0.03, 0.04],
        is_training=False,
    )
    device = torch.device("cuda:0" if torch.cuda.is_available() else "cpu")
    net.to(device)
    checkpoint = torch.load(cfgs.checkpoint_path)
    net.load_state_dict(checkpoint["model_state_dict"])
    print("-> loaded checkpoint %s (epoch: %d)" % (cfgs.checkpoint_path, checkpoint["epoch"]))
    net.eval()
    return net


def build_workspace_mask(depth, roi_str):
    mask = depth > 0
    if not roi_str:
        return mask
    vals = [int(v.strip()) for v in roi_str.split(",")]
    if len(vals) != 4:
        raise ValueError("--roi must be x1,y1,x2,y2")
    x1, y1, x2, y2 = vals
    h, w = depth.shape
    x1 = max(0, min(x1, w - 1))
    x2 = max(0, min(x2, w))
    y1 = max(0, min(y1, h - 1))
    y2 = max(0, min(y2, h))
    roi_mask = np.zeros_like(mask, dtype=bool)
    roi_mask[y1:y2, x1:x2] = True
    return mask & roi_mask


def sample_points(cloud_masked, color_masked, num_point):
    if len(cloud_masked) == 0:
        raise RuntimeError("No valid workspace points. Check depth/roi.")
    if len(cloud_masked) >= num_point:
        idxs = np.random.choice(len(cloud_masked), num_point, replace=False)
    else:
        idxs1 = np.arange(len(cloud_masked))
        idxs2 = np.random.choice(len(cloud_masked), num_point - len(cloud_masked), replace=True)
        idxs = np.concatenate([idxs1, idxs2], axis=0)
    return cloud_masked[idxs], color_masked[idxs]


def capture_frame(cfgs):
    try:
        import pyrealsense2 as rs
    except ImportError as exc:
        raise ImportError(
            "pyrealsense2 is required for D435 demo. Install librealsense + pyrealsense2."
        ) from exc

    last_err = None
    for attempt in range(1, 4):
        pipeline = rs.pipeline()
        try:
            rs_cfg = rs.config()
            rs_cfg.enable_device(cfgs.serial)
            rs_cfg.enable_stream(rs.stream.depth, cfgs.width, cfgs.height, rs.format.z16, cfgs.fps)
            rs_cfg.enable_stream(rs.stream.color, cfgs.width, cfgs.height, rs.format.bgr8, cfgs.fps)

            profile = pipeline.start(rs_cfg)
            align = rs.align(rs.stream.color)
            depth_scale = profile.get_device().first_depth_sensor().get_depth_scale()
            if depth_scale <= 0:
                raise RuntimeError("Invalid depth scale from RealSense.")

            # Grab the first valid aligned frame; avoid long warmup dependency.
            depth_frame = None
            color_frame = None
            deadline = time.time() + 24.0
            while time.time() < deadline:
                frames = pipeline.wait_for_frames(timeout_ms=8000)
                aligned = align.process(frames)
                depth_frame = aligned.get_depth_frame()
                color_frame = aligned.get_color_frame()
                if depth_frame and color_frame:
                    break
            if not depth_frame or not color_frame:
                raise RuntimeError("Failed to capture aligned depth/color frame within 20s.")

            depth = np.asanyarray(depth_frame.get_data())  # uint16 raw depth
            color_bgr = np.asanyarray(color_frame.get_data())
            color = color_bgr[:, :, ::-1].astype(np.float32) / 255.0

            intr = color_frame.profile.as_video_stream_profile().intrinsics
            camera = CameraInfo(
                intr.width,
                intr.height,
                intr.fx,
                intr.fy,
                intr.ppx,
                intr.ppy,
                1.0 / depth_scale,  # depth(m) = depth_raw / scale
            )
            return depth, color, camera
        except Exception as exc:  # noqa: BLE001
            last_err = exc
            print(f"[WARN] RealSense capture attempt {attempt}/3 failed: {exc}")
            # 连续超时时主动做一次硬件重置，提高下一次抓帧成功率
            if "Frame didn't arrive" in str(exc) or "resource busy" in str(exc).lower():
                hardware_reset_device(rs, cfgs.serial, wait_seconds=2.5)
            time.sleep(1.0)
        finally:
            try:
                pipeline.stop()
            except Exception:  # noqa: BLE001
                pass
    print(f"[WARN] Depth+color capture failed after retries, fallback to depth-only mode: {last_err}")
    return capture_depth_only(cfgs, rs)


def capture_depth_only(cfgs, rs):
    last_err = None
    for attempt in range(1, 4):
        pipeline = rs.pipeline()
        try:
            rs_cfg = rs.config()
            rs_cfg.enable_device(cfgs.serial)
            rs_cfg.enable_stream(rs.stream.depth, cfgs.width, cfgs.height, rs.format.z16, cfgs.fps)
            profile = pipeline.start(rs_cfg)
            depth_scale = profile.get_device().first_depth_sensor().get_depth_scale()
            if depth_scale <= 0:
                raise RuntimeError("Invalid depth scale from RealSense in depth-only mode.")

            depth_frame = None
            deadline = time.time() + 24.0
            while time.time() < deadline:
                frames = pipeline.wait_for_frames(timeout_ms=8000)
                depth_frame = frames.get_depth_frame()
                if depth_frame:
                    break
            if not depth_frame:
                raise RuntimeError("Failed to capture depth frame within 24s.")

            depth = np.asanyarray(depth_frame.get_data())
            intr = depth_frame.profile.as_video_stream_profile().intrinsics
            color = np.zeros((intr.height, intr.width, 3), dtype=np.float32)
            camera = CameraInfo(
                intr.width,
                intr.height,
                intr.fx,
                intr.fy,
                intr.ppx,
                intr.ppy,
                1.0 / depth_scale,
            )
            print("[INFO] Running in depth-only fallback mode (color is zeros).")
            return depth, color, camera
        except Exception as exc:  # noqa: BLE001
            last_err = exc
            print(f"[WARN] Depth-only capture attempt {attempt}/3 failed: {exc}")
            if "Frame didn't arrive" in str(exc) or "resource busy" in str(exc).lower():
                hardware_reset_device(rs, cfgs.serial, wait_seconds=2.5)
            time.sleep(1.0)
        finally:
            try:
                pipeline.stop()
            except Exception:  # noqa: BLE001
                pass
    raise RuntimeError(f"Depth-only capture failed after retries: {last_err}")


def to_end_points(depth, color, camera, cfgs):
    cloud = create_point_cloud_from_depth_image(depth, camera, organized=True)
    workspace_mask = build_workspace_mask(depth, cfgs.roi)
    cloud_masked = cloud[workspace_mask]
    color_masked = color[workspace_mask]
    cloud_sampled, color_sampled = sample_points(cloud_masked, color_masked, cfgs.num_point)

    cloud_o3d = o3d.geometry.PointCloud()
    cloud_o3d.points = o3d.utility.Vector3dVector(cloud_masked.astype(np.float32))
    cloud_o3d.colors = o3d.utility.Vector3dVector(color_masked.astype(np.float32))

    device = torch.device("cuda:0" if torch.cuda.is_available() else "cpu")
    end_points = {
        "point_clouds": torch.from_numpy(cloud_sampled[np.newaxis].astype(np.float32)).to(device),
        "cloud_colors": color_sampled,
    }
    return end_points, cloud_o3d


def infer_grasp(net, end_points):
    with torch.no_grad():
        end_points = net(end_points)
        grasp_preds = pred_decode(end_points)
    return GraspGroup(grasp_preds[0].detach().cpu().numpy())


def print_top1(gg):
    if len(gg) == 0:
        print("[WARN] No grasp found after post processing.")
        return
    top = gg[0]
    print("[INFO] Top-1 grasp:")
    print(f"  score: {top.score:.6f}")
    print(f"  width/height/depth: {top.width:.6f}, {top.height:.6f}, {top.depth:.6f}")
    print(f"  translation (x,y,z): {top.translation}")
    print("  rotation:")
    print(top.rotation_matrix)
    print(f"  object_id: {top.object_id}")


def build_gripper_geometries(gg, highlight_top1=True):
    """构建可视化夹爪：Top-1红色，其余绿色。"""
    geometries = []
    for i in range(len(gg)):
        if highlight_top1 and i == 0:
            geom = gg[i].to_open3d_geometry(color=(1.0, 0.0, 0.0))
        else:
            geom = gg[i].to_open3d_geometry(color=(0.0, 0.8, 0.0))
        geometries.append(geom)
    return geometries


def maybe_save(gg, cfgs):
    if cfgs.save_npy:
        save_path = cfgs.save_npy
    elif cfgs.dump_dir:
        save_dir = os.path.join(cfgs.dump_dir, "scene_live", "realsense")
        os.makedirs(save_dir, exist_ok=True)
        save_path = os.path.join(save_dir, f"{cfgs.frame_id:04d}.npy")
    else:
        return
    os.makedirs(os.path.dirname(save_path), exist_ok=True)
    gg.save_npy(save_path)
    print(f"[INFO] Saved dump-like grasp array to: {save_path}")


def main():
    cfgs = parse_args()
    t0 = time.time()
    net = get_net(cfgs)
    depth, color, camera = capture_frame(cfgs)
    end_points, cloud_o3d = to_end_points(depth, color, camera, cfgs)
    gg = infer_grasp(net, end_points)

    if cfgs.collision_thresh > 0:
        mfcdetector = ModelFreeCollisionDetector(np.asarray(cloud_o3d.points), voxel_size=cfgs.voxel_size)
        collision_mask = mfcdetector.detect(gg, approach_dist=0.05, collision_thresh=cfgs.collision_thresh)
        gg = gg[~collision_mask]

    maybe_save(gg, cfgs)

    # 可视化候选：NMS + 分数排序 + topk截断
    gg_vis = gg.nms()
    gg_vis.sort_by_score()
    gg_vis = gg_vis[: min(cfgs.topk, len(gg_vis))]
    print_top1(gg_vis)
    print(f"[INFO] End-to-end latency: {time.time() - t0:.3f}s")

    if not cfgs.no_vis:
        grippers = build_gripper_geometries(gg_vis, highlight_top1=(not cfgs.no_highlight_top1))
        o3d.visualization.draw_geometries([cloud_o3d, *grippers])


if __name__ == "__main__":
    main()
