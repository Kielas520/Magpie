"""Real-time GraspNet inference demo with synchronized 2D + 3D visualization.

Features:
- Continuous camera capture loop (Azure Kinect via pyk4a).
- Real-time grasp detection with the best pose re-projected to 2D.
- 2D window: live color image with grasp rectangle overlay + score text.
- 3D window: point cloud with Top-K gripper meshes (best in red, others green).
- FPS counter displayed on the 2D window.
- Press 'q' on the OpenCV window to quit.
"""

import argparse
import os
import sys
import time
from collections import deque

import cv2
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


def parse_args():
    parser = argparse.ArgumentParser(description="Real-time grasp detection demo")
    parser.add_argument("--checkpoint_path", required=True, help="Model checkpoint path")
    parser.add_argument("--camera", default="kinect", choices=["kinect", "realsense"],
                        help="Camera type: kinect (Azure Kinect) or realsense (D435)")
    # Device
    parser.add_argument("--serial", default="000008613612", help="Camera serial number")
    parser.add_argument("--device_id", type=int, default=0, help="Camera device index")
    # Capture
    parser.add_argument("--color_resolution", default="720p",
                        choices=["720p", "1080p", "1536p", "2160p", "3072p"])
    parser.add_argument("--depth_mode", default="nfov_unbinned",
                        choices=["nfov_2x2binned", "nfov_unbinned", "wfov_2x2binned", "wfov_unbinned"])
    parser.add_argument("--fps", type=int, default=30, choices=[5, 15, 30])
    parser.add_argument("--aligned", action="store_true", help="Align depth to color")
    parser.add_argument("--depth_scale", type=float, default=1000.0,
                        help="depth(m) = depth_raw / depth_scale")
    # Model
    parser.add_argument("--num_point", type=int, default=20000)
    parser.add_argument("--num_view", type=int, default=300)
    # Post-processing
    parser.add_argument("--collision_thresh", type=float, default=0.0, help="0 to disable")
    parser.add_argument("--voxel_size", type=float, default=0.01)
    parser.add_argument("--roi", default="", help="x1,y1,x2,y2 workspace crop in pixels")
    # Visualization
    parser.add_argument("--topk_3d", type=int, default=10, help="Num grippers in 3D view")
    parser.add_argument("--topk_2d", type=int, default=1, help="Num grasps on 2D image")
    parser.add_argument("--no_3d", action="store_true", help="Disable 3D window")
    parser.add_argument("--no_2d", action="store_true", help="Disable 2D window")
    # Manual intrinsics fallback
    parser.add_argument("--fx", type=float, default=0.0)
    parser.add_argument("--fy", type=float, default=0.0)
    parser.add_argument("--cx", type=float, default=0.0)
    parser.add_argument("--cy", type=float, default=0.0)
    # RealSense specific
    parser.add_argument("--rs_width", type=int, default=1280)
    parser.add_argument("--rs_height", type=int, default=720)
    return parser.parse_args()


# ==========================  Model  ==========================

def get_net(cfgs):
    net = GraspNet(
        input_feature_dim=0, num_view=cfgs.num_view, num_angle=12, num_depth=4,
        cylinder_radius=0.05, hmin=-0.02,
        hmax_list=[0.01, 0.02, 0.03, 0.04], is_training=False,
    )
    device = torch.device("cuda:0" if torch.cuda.is_available() else "cpu")
    net.to(device)
    checkpoint = torch.load(cfgs.checkpoint_path)
    net.load_state_dict(checkpoint["model_state_dict"])
    print(f"-> loaded checkpoint {cfgs.checkpoint_path} (epoch: {checkpoint['epoch']})")
    net.eval()
    return net


# ========================  Data Processing  ======================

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
        raise RuntimeError("No valid workspace points.")
    if len(cloud_masked) >= num_point:
        idxs = np.random.choice(len(cloud_masked), num_point, replace=False)
    else:
        idxs1 = np.arange(len(cloud_masked))
        idxs2 = np.random.choice(len(cloud_masked), num_point - len(cloud_masked), replace=True)
        idxs = np.concatenate([idxs1, idxs2])
    return cloud_masked[idxs], color_masked[idxs]


def to_end_points(depth, color_rgb, camera, cfgs):
    cloud = create_point_cloud_from_depth_image(depth, camera, organized=True)
    workspace_mask = build_workspace_mask(depth, cfgs.roi)
    cloud_masked = cloud[workspace_mask]
    color_masked = color_rgb[workspace_mask]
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


# =====================  2D Projection & Drawing  =================

def project_grasps_to_2d(gg, camera, topk=1):
    """Project top-K 6D grasps to 2D pixel coords using actual camera intrinsics."""
    if len(gg) == 0:
        return []

    fx, fy, cx, cy = camera.fx, camera.fy, camera.cx, camera.cy
    results = []
    height = 0.02

    for idx in range(min(topk, len(gg))):
        g = gg[idx]
        t = g.translation
        R = g.rotation_matrix
        w = g.width

        kp = np.zeros((4, 3), dtype=np.float32)
        kp[:, 0] = -0.02
        kp[1:, 1] = -w / 2
        kp[2, 2] = height / 2
        kp[3, 2] = -height / 2
        kp = (R @ kp.T).T + t

        kp_2d = np.zeros((4, 2))
        for j in range(4):
            z = max(kp[j, 2], 1e-6)
            kp_2d[j, 0] = kp[j, 0] / z * fx + cx
            kp_2d[j, 1] = kp[j, 1] / z * fy + cy

        height_2d = np.linalg.norm(kp_2d[2] - kp_2d[3])
        results.append((kp_2d[0], kp_2d[1], kp_2d[2], kp_2d[3], height_2d, float(g.score)))

    return results


def draw_grasps_2d(img_bgr, projections):
    """Draw grasp rectangles on a BGR image."""
    result = img_bgr.copy()
    for i, (center, open_pt, _left, _right, h2d, score) in enumerate(projections):
        axis = open_pt - center
        normal = np.array([-axis[1], axis[0]])
        nm = np.linalg.norm(normal)
        normal = normal / nm * (h2d / 2) if nm > 1e-6 else np.zeros(2)

        p1 = center + normal + axis
        p2 = center + normal - axis
        p3 = center - normal - axis
        p4 = center - normal + axis

        if i == 0:
            thin, thick = (0, 0, 255), (255, 0, 0)
        else:
            thin, thick = (0, 255, 0), (0, 255, 255)

        cv2.line(result, (int(p1[0]), int(p1[1])), (int(p2[0]), int(p2[1])), thin, 1)
        cv2.line(result, (int(p2[0]), int(p2[1])), (int(p3[0]), int(p3[1])), thick, 3)
        cv2.line(result, (int(p3[0]), int(p3[1])), (int(p4[0]), int(p4[1])), thin, 1)
        cv2.line(result, (int(p4[0]), int(p4[1])), (int(p1[0]), int(p1[1])), thick, 3)
        cv2.putText(result, f"{score:.2f}", (int(center[0]), int(center[1] - 10)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
    return result


# ==================  Camera Capture  ================

def _init_kinect(cfgs):
    from pyk4a import Config, PyK4A
    from pyk4a import ColorResolution, DepthMode, FPS

    color_map = {"720p": ColorResolution.RES_720P, "1080p": ColorResolution.RES_1080P}
    depth_map = {
        "nfov_unbinned": DepthMode.NFOV_UNBINNED,
        "nfov_2x2binned": DepthMode.NFOV_2X2BINNED,
        "wfov_unbinned": DepthMode.WFOV_UNBINNED,
        "wfov_2x2binned": DepthMode.WFOV_2X2BINNED,
    }
    fps_map = {5: FPS.FPS_5, 15: FPS.FPS_15, 30: FPS.FPS_30}

    config = Config(
        color_resolution=color_map[cfgs.color_resolution],
        depth_mode=depth_map[cfgs.depth_mode],
        camera_fps=fps_map[cfgs.fps],
        synchronized_images_only=True,
    )
    k4a = PyK4A(config=config, device_id=cfgs.device_id)
    k4a.start()
    actual_serial = getattr(k4a, "serial", "") or getattr(k4a, "device_serial_number", "")
    if actual_serial and cfgs.serial and actual_serial != cfgs.serial:
        raise RuntimeError(f"Serial mismatch: got {actual_serial}, expected {cfgs.serial}")
    print(f"[INFO] Kinect serial: {actual_serial}")
    return k4a


def _grab_kinect(k4a, cfgs):
    capture = k4a.get_capture()
    if capture is None:
        return None
    depth = capture.transformed_depth if cfgs.aligned else capture.depth
    color_bgra = capture.color
    if depth is None or color_bgra is None:
        return None
    color_bgr = color_bgra[:, :, :3]
    color_rgb = color_bgr[:, :, ::-1].astype(np.float32) / 255.0

    try:
        from pyk4a.calibration import CalibrationType
        calib = k4a.calibration
        cam_type = CalibrationType.COLOR if cfgs.aligned else CalibrationType.DEPTH
        matrix = calib.get_camera_matrix(cam_type)
        fx, fy, cx, cy = matrix[0, 0], matrix[1, 1], matrix[0, 2], matrix[1, 2]
    except Exception:
        if cfgs.fx > 0 and cfgs.fy > 0:
            fx, fy, cx, cy = cfgs.fx, cfgs.fy, cfgs.cx, cfgs.cy
        else:
            raise RuntimeError("Cannot get intrinsics. Pass --fx --fy --cx --cy manually.")

    h, w = depth.shape
    camera = CameraInfo(w, h, fx, fy, cx, cy, cfgs.depth_scale)
    return depth, color_bgr, color_rgb, camera


def _stop_kinect(k4a):
    k4a.stop()


def _init_realsense(cfgs):
    import pyrealsense2 as rs
    cfg = rs.config()
    cfg.enable_device(cfgs.serial)
    cfg.enable_stream(rs.stream.depth, cfgs.rs_width, cfgs.rs_height, rs.format.z16, cfgs.fps)
    cfg.enable_stream(rs.stream.color, cfgs.rs_width, cfgs.rs_height, rs.format.bgr8, cfgs.fps)

    pipe = rs.pipeline()
    profile = pipe.start(cfg)
    align = rs.align(rs.stream.color)
    depth_sensor = profile.get_device().first_depth_sensor()
    depth_scale = depth_sensor.get_depth_scale()

    intr = profile.get_stream(rs.stream.color).as_video_stream_profile().intrinsics
    print(f"[INFO] RealSense D435 started (serial={cfgs.serial})")
    return pipe, align, depth_scale, intr


def _grab_realsense(cfgs, pipe, align, depth_scale, intr):
    import pyrealsense2 as rs
    frames = pipe.wait_for_frames(timeout_ms=5000)
    aligned = align.process(frames)
    depth_frame = aligned.get_depth_frame()
    color_frame = aligned.get_color_frame()
    if not depth_frame or not color_frame:
        return None
    depth = np.asanyarray(depth_frame.get_data())
    color_bgr = np.asanyarray(color_frame.get_data())
    color_rgb = color_bgr[:, :, ::-1].astype(np.float32) / 255.0
    camera = CameraInfo(intr.width, intr.height, intr.fx, intr.fy, intr.ppx, intr.ppy, 1.0 / depth_scale)
    return depth, color_bgr, color_rgb, camera


def _stop_realsense(pipe):
    pipe.stop()


# ===============  3D Visualizer  =================

class RealTimeVisualizer3D:
    def __init__(self):
        self.vis = o3d.visualization.Visualizer()
        self.vis.create_window(window_name="3D Grasp Detection", width=960, height=720)
        self.cloud = o3d.geometry.PointCloud()
        self.grippers = []
        self.is_first = True

    def update(self, points, colors, grasps, topk=10):
        self.cloud.points = o3d.utility.Vector3dVector(points.astype(np.float32))
        self.cloud.colors = o3d.utility.Vector3dVector(colors.astype(np.float32))

        if self.is_first:
            self.vis.add_geometry(self.cloud)
            ctr = self.vis.get_view_control()
            ctr.set_front([0, 0, -1])
            ctr.set_up([0, -1, 0])
            self.is_first = False
        else:
            self.vis.update_geometry(self.cloud)

        for mesh in self.grippers:
            self.vis.remove_geometry(mesh, reset_bounding_box=False)
        self.grippers.clear()

        for i in range(min(topk, len(grasps))):
            color = (1.0, 0.0, 0.0) if i == 0 else (0.0, 0.8, 0.0)
            mesh = grasps[i].to_open3d_geometry(color=color)
            self.vis.add_geometry(mesh, reset_bounding_box=False)
            self.grippers.append(mesh)

        alive = self.vis.poll_events()
        self.vis.update_renderer()
        return alive

    def poll_events(self):
        return self.vis.poll_events()

    def update_renderer(self):
        self.vis.update_renderer()

    def close(self):
        self.vis.destroy_window()


# ================  Main Loop  ===================

def main():
    cfgs = parse_args()

    print("[INFO] Loading model...")
    net = get_net(cfgs)

    # ---------- camera init ----------
    if cfgs.camera == "kinect":
        print("[INFO] Initializing Azure Kinect...")
        cam = _init_kinect(cfgs)
        grab_fn = lambda: _grab_kinect(cam, cfgs)
        stop_fn = lambda: _stop_kinect(cam)
    else:
        print("[INFO] Initializing RealSense D435...")
        pipe, align, rs_scale, rs_intr = _init_realsense(cfgs)
        grab_fn = lambda: _grab_realsense(cfgs, pipe, align, rs_scale, rs_intr)
        stop_fn = lambda: _stop_realsense(pipe)

    # ---------- 3D visualizer ----------
    vis_3d = None
    if not cfgs.no_3d:
        vis_3d = RealTimeVisualizer3D()

    # ---------- FPS tracking ----------
    frame_times = deque(maxlen=30)

    print("\n[INFO] Real-time loop started.  Press 'q' on the OpenCV window to quit.\n")

    try:
        while True:
            loop_start = time.time()

            frame_data = grab_fn()
            if frame_data is None:
                if vis_3d:
                    vis_3d.poll_events()
                    vis_3d.update_renderer()
                if cv2.waitKey(1) & 0xFF == ord('q'):
                    break
                continue

            depth, color_bgr, color_rgb, camera = frame_data

            try:
                end_points, cloud_o3d = to_end_points(depth, color_rgb, camera, cfgs)
            except RuntimeError:
                continue

            gg = infer_grasp(net, end_points)

            if cfgs.collision_thresh > 0 and len(gg) > 0:
                mfcdetector = ModelFreeCollisionDetector(
                    np.asarray(cloud_o3d.points), voxel_size=cfgs.voxel_size
                )
                collision_mask = mfcdetector.detect(
                    gg, approach_dist=0.05, collision_thresh=cfgs.collision_thresh
                )
                gg = gg[~collision_mask]

            gg_vis = gg.nms()
            gg_vis.sort_by_score()
            gg_vis = gg_vis[: max(cfgs.topk_3d, cfgs.topk_2d)]

            if len(gg_vis) > 0:
                top = gg_vis[0]
                sys.stdout.write(
                    "\r[Top-1] score={:.3f}  w={:.3f}m  xyz=({:.3f},{:.3f},{:.3f})  ".format(
                        top.score, top.width,
                        top.translation[0], top.translation[1], top.translation[2]
                    )
                )
                sys.stdout.flush()

            # ---------- 2D ----------
            if not cfgs.no_2d:
                projections = project_grasps_to_2d(gg_vis, camera, topk=cfgs.topk_2d)
                img_2d = draw_grasps_2d(color_bgr, projections)
                frame_times.append(time.time() - loop_start)
                fps = len(frame_times) / sum(frame_times) if frame_times else 0
                cv2.putText(img_2d, f"FPS: {fps:.1f}", (10, 30),
                            cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 255, 0), 2)
                cv2.imshow("2D Grasp Detection", img_2d)

            # ---------- 3D ----------
            if vis_3d:
                alive = vis_3d.update(
                    np.asarray(cloud_o3d.points),
                    np.asarray(cloud_o3d.colors),
                    gg_vis, topk=cfgs.topk_3d,
                )
                if not alive:
                    break

            key = cv2.waitKey(1) & 0xFF
            if key == ord('q'):
                break

    except KeyboardInterrupt:
        pass
    finally:
        if vis_3d:
            vis_3d.close()
        stop_fn()
        cv2.destroyAllWindows()
        print("\n[INFO] Demo finished.")


if __name__ == "__main__":
    main()
