"""Azure Kinect 单帧抓取演示脚本。

用途：
1) 从 Azure Kinect 采集一帧 RGB-D（可选深度对齐到彩色）。
2) 运行 GraspNet 推理，得到抓取候选。
3) 可选碰撞过滤、NMS 与 Top-K 可视化。
4) 输出 Top-1 位姿，并可保存为 dump-like npy 文件。
"""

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
from pc_dewarp import compute_table_rotation


def parse_args():
    """解析命令行参数。

    参数逐项说明：

    一、模型与设备
    - checkpoint_path: 模型权重路径（必填）。
    - serial: Kinect 序列号，避免打开错误设备。
    - device_id: 设备索引，多设备时用于切换。

    二、采集配置
    - color_resolution: 彩色分辨率档位（推荐 720p）。
    - depth_mode: 深度模式（常用 nfov_unbinned）。
    - fps: 帧率，支持 5/15/30。
    - aligned: 是否使用“深度对齐到彩色”。
    - depth_scale: 深度缩放（默认 1000，即毫米到米）。

    三、推理与过滤
    - num_point: 点云采样点数（默认 20000）。
    - num_view: 视角数（默认 300）。
    - collision_thresh: 碰撞过滤阈值，0 表示关闭。
    - voxel_size: 碰撞检测体素大小。
    - topk: 可视化显示前 K 个抓取。
    - no_highlight_top1: 是否取消 Top-1 红色高亮。
    - roi: 工作区裁剪（x1,y1,x2,y2）。

    四、输出与调试
    - save_npy: 直接保存到指定文件。
    - dump_dir: 保存到 scene_live/kinect/xxxx.npy 结构。
    - frame_id: dump 文件编号。
    - no_vis: 不打开 Open3D 窗口。
    - fx/fy/cx/cy: SDK 取不到内参时手动指定。
    """
    parser = argparse.ArgumentParser()
    # [模型与设备]
    # 模型权重文件路径（必填），Kinect 推荐 checkpoint-kn.tar
    parser.add_argument("--checkpoint_path", required=True, help="Model checkpoint path")
    # Kinect 序列号，启动时会校验，避免连错相机
    parser.add_argument("--serial", default="000008613612", help="Azure Kinect serial (for verification)")
    # 设备索引（单设备一般 0；多设备时按枚举顺序切换）
    parser.add_argument("--device_id", type=int, default=0, help="Azure Kinect device index")
    # [采集配置]
    # 彩色分辨率：720p/1080p/...；720p 在本机实测更稳
    parser.add_argument("--color_resolution", default="720p", choices=["720p", "1080p", "1536p", "2160p", "3072p"], help="Azure Kinect color resolution")
    # 深度模式：桌面抓取常用 nfov_unbinned
    parser.add_argument("--depth_mode", default="nfov_unbinned", choices=["nfov_2x2binned", "nfov_unbinned", "wfov_2x2binned", "wfov_unbinned"], help="Azure Kinect depth mode")
    # 帧率（5/15/30）：越高实时性越好，但链路稳定要求更高
    parser.add_argument("--fps", type=int, default=30, choices=[5, 15, 30], help="Camera FPS")
    # 深度对齐到彩色：建议开启，便于 ROI 与 RGB 可视化一致
    parser.add_argument("--aligned", action="store_true", help="Use depth aligned to color (recommended)")
    # 深度缩放：depth(m)=depth_raw/depth_scale（Kinect 常见 1000）
    parser.add_argument("--depth_scale", type=float, default=1000.0, help="Depth scale: depth(m)=depth_raw/depth_scale")
    # [推理与过滤]
    # 网络采样点数：增大更细致但更慢
    parser.add_argument("--num_point", type=int, default=20000, help="Point Number")
    # 离散视角数：建议保持 300 与训练配置一致
    parser.add_argument("--num_view", type=int, default=300, help="View Number")
    # 碰撞过滤阈值：0 关闭；>0 会过滤“疑似穿模”抓取
    parser.add_argument("--collision_thresh", type=float, default=0.02, help="Collision threshold; set 0 to disable")
    # 碰撞体素大小：影响碰撞判定精细度
    parser.add_argument("--voxel_size", type=float, default=0.01, help="Voxel size for collision detection")
    # 可视化显示前 K 个候选抓取框
    parser.add_argument("--topk", type=int, default=50, help="Top K grasps for visualization")
    # 关闭 Top-1 红色高亮（默认开启红色高亮）
    parser.add_argument("--no_highlight_top1", action="store_true", help="Do not highlight Top-1 in red")
    # 工作区裁剪（x1,y1,x2,y2），用于抑制边缘误检
    parser.add_argument("--roi", default="", help="Workspace ROI in pixels: x1,y1,x2,y2 (optional)")
    parser.add_argument("--dewarp", action="store_true", default=True, help="Dewarp point cloud to simulate top-down view")
    parser.add_argument("--no_dewarp", action="store_false", dest="dewarp", help="Disable dewarp")
    # [输出与调试]
    # 保存到指定单文件（优先于 dump_dir）
    parser.add_argument("--save_npy", default="", help="Optional output path to save dump-like npy")
    # 按 scene_live/kinect/xxxx.npy 结构保存
    parser.add_argument("--dump_dir", default="", help="Optional dump dir; saves as scene_live/kinect/xxxx.npy")
    # dump 文件编号
    parser.add_argument("--frame_id", type=int, default=0, help="Frame id for dump_dir naming")
    # 关闭 Open3D 窗口（无 GUI 或批处理时使用）
    parser.add_argument("--no_vis", action="store_true", help="Do not open Open3D window")
    # 手动内参兜底（仅 SDK 无法返回内参时使用）
    parser.add_argument("--fx", type=float, default=0.0, help="Manual fx if calibration API is unavailable")
    parser.add_argument("--fy", type=float, default=0.0, help="Manual fy if calibration API is unavailable")
    parser.add_argument("--cx", type=float, default=0.0, help="Manual cx if calibration API is unavailable")
    parser.add_argument("--cy", type=float, default=0.0, help="Manual cy if calibration API is unavailable")
    return parser.parse_args()


def get_net(cfgs):
    """加载 GraspNet 网络与 checkpoint。"""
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
    """根据深度有效点与 ROI 构建工作区掩码。"""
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
    """将工作区点云采样到固定点数，满足网络输入要求。"""
    if len(cloud_masked) == 0:
        raise RuntimeError("No valid workspace points. Check depth/roi.")
    if len(cloud_masked) >= num_point:
        idxs = np.random.choice(len(cloud_masked), num_point, replace=False)
    else:
        idxs1 = np.arange(len(cloud_masked))
        idxs2 = np.random.choice(len(cloud_masked), num_point - len(cloud_masked), replace=True)
        idxs = np.concatenate([idxs1, idxs2], axis=0)
    return cloud_masked[idxs], color_masked[idxs]


def _get_calibration_intrinsics(k4a, aligned, cfgs):
    """优先从 Kinect SDK 标定中读取内参。"""
    try:
        from pyk4a.calibration import CalibrationType
    except Exception:
        CalibrationType = None
    if CalibrationType is None:
        return None
    try:
        calib = k4a.calibration
        camera_type = CalibrationType.COLOR if aligned else CalibrationType.DEPTH
        matrix = calib.get_camera_matrix(camera_type)
        return float(matrix[0, 0]), float(matrix[1, 1]), float(matrix[0, 2]), float(matrix[1, 2])
    except Exception:
        return None


def _manual_intrinsics(cfgs):
    """当 SDK 无法返回内参时，允许手动传入 fx/fy/cx/cy。"""
    if cfgs.fx > 0 and cfgs.fy > 0 and cfgs.cx > 0 and cfgs.cy > 0:
        return float(cfgs.fx), float(cfgs.fy), float(cfgs.cx), float(cfgs.cy)
    return None


def capture_frame(cfgs):
    """采集 Kinect 单帧并构造 CameraInfo。

    返回：
    - depth: uint16 深度图（raw）
    - color: float32 RGB 图（0~1）
    - camera: CameraInfo（用于深度反投影）
    """
    try:
        from pyk4a import Config, PyK4A
        from pyk4a import ColorResolution, DepthMode, FPS
    except ImportError as exc:
        raise ImportError(
            "pyk4a is required for Kinect demo. Install Azure Kinect SDK + pyk4a first."
        ) from exc

    color_map = {
        "720p": ColorResolution.RES_720P,
        "1080p": ColorResolution.RES_1080P,
        "1536p": ColorResolution.RES_1536P,
        "2160p": ColorResolution.RES_2160P,
        "3072p": ColorResolution.RES_3072P,
    }
    depth_map = {
        "nfov_2x2binned": DepthMode.NFOV_2X2BINNED,
        "nfov_unbinned": DepthMode.NFOV_UNBINNED,
        "wfov_2x2binned": DepthMode.WFOV_2X2BINNED,
        "wfov_unbinned": DepthMode.WFOV_UNBINNED,
    }
    fps_map = {5: FPS.FPS_5, 15: FPS.FPS_15, 30: FPS.FPS_30}

    config = Config(
        color_resolution=color_map[cfgs.color_resolution],
        depth_mode=depth_map[cfgs.depth_mode],
        camera_fps=fps_map[cfgs.fps],
        synchronized_images_only=True,
    )

    # 允许重试，减少偶发采集失败导致的直接退出。
    last_err = None
    for attempt in range(1, 4):
        k4a = PyK4A(config=config, device_id=cfgs.device_id)
        try:
            k4a.start()

            actual_serial = getattr(k4a, "serial", "") or getattr(k4a, "device_serial_number", "")
            if actual_serial and cfgs.serial and actual_serial != cfgs.serial:
                raise RuntimeError(
                    f"Connected Kinect serial mismatch: got {actual_serial}, expected {cfgs.serial}"
                )
            if actual_serial:
                print(f"[INFO] Kinect serial: {actual_serial}")

            capture = None
            deadline = time.time() + 20.0
            while time.time() < deadline:
                cap = k4a.get_capture()
                if cap is None:
                    continue
                depth_frame = cap.transformed_depth if cfgs.aligned else cap.depth
                color_frame = cap.color
                if depth_frame is not None and color_frame is not None:
                    capture = cap
                    break
                time.sleep(0.02)

            if capture is None:
                raise RuntimeError("Failed to capture synchronized color/depth from Kinect within 20s.")

            depth = capture.transformed_depth if cfgs.aligned else capture.depth
            color_bgra = capture.color
            color_bgr = color_bgra[:, :, :3]
            color = color_bgr[:, :, ::-1].astype(np.float32) / 255.0

            intr = _get_calibration_intrinsics(k4a, cfgs.aligned, cfgs)
            if intr is None:
                intr = _manual_intrinsics(cfgs)
            if intr is None:
                raise RuntimeError(
                    "Unable to get Kinect intrinsics from SDK. Please pass --fx --fy --cx --cy."
                )
            fx, fy, cx, cy = intr
            camera = CameraInfo(depth.shape[1], depth.shape[0], fx, fy, cx, cy, cfgs.depth_scale)
            return depth, color, camera
        except Exception as exc:  # noqa: BLE001
            last_err = exc
            print(f"[WARN] Kinect capture attempt {attempt}/3 failed: {exc}")
            time.sleep(1.0)
        finally:
            try:
                k4a.stop()
            except Exception:
                pass
    raise RuntimeError(f"Kinect capture failed after retries: {last_err}")


def to_end_points(depth, color, camera, cfgs, dewarp=True):
    """将 RGB-D 转成网络输入 end_points，并返回 Open3D 点云。

    Returns:
        end_points: dict, 网络输入
        cloud_o3d: Open3D 点云（相机坐标系，用于可视化）
        dewarp_R: 3x3 dewarp 旋转矩阵，或 None（仅当 dewarp=True 时返回）
    """
    cloud = create_point_cloud_from_depth_image(depth, camera, organized=True)
    workspace_mask = build_workspace_mask(depth, cfgs.roi)
    cloud_masked = cloud[workspace_mask]
    color_masked = color[workspace_mask]
    cloud_sampled, color_sampled = sample_points(cloud_masked, color_masked, cfgs.num_point)

    dewarp_R = None
    if dewarp:
        dewarp_R = compute_table_rotation(depth, camera, depth_scale=camera.scale)
        if dewarp_R is not None:
            cloud_sampled = np.dot(cloud_sampled, dewarp_R.T)

    cloud_o3d = o3d.geometry.PointCloud()
    cloud_o3d.points = o3d.utility.Vector3dVector(cloud_masked.astype(np.float32))
    cloud_o3d.colors = o3d.utility.Vector3dVector(color_masked.astype(np.float32))

    device = torch.device("cuda:0" if torch.cuda.is_available() else "cpu")
    end_points = {
        "point_clouds": torch.from_numpy(cloud_sampled[np.newaxis].astype(np.float32)).to(device),
        "cloud_colors": color_sampled,
    }
    return end_points, cloud_o3d, dewarp_R


def infer_grasp(net, end_points):
    """执行网络前向并解码为 GraspGroup。"""
    with torch.no_grad():
        end_points = net(end_points)
        grasp_preds = pred_decode(end_points)
    return GraspGroup(grasp_preds[0].detach().cpu().numpy())


def print_top1(gg):
    """按统一格式打印 Top-1 抓取位姿。"""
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
    """构建可视化夹爪：Top-1 红色，其余绿色。"""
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
    """按 save_npy / dump_dir 规则保存抓取结果。"""
    if cfgs.save_npy:
        save_path = cfgs.save_npy
    elif cfgs.dump_dir:
        save_dir = os.path.join(cfgs.dump_dir, "scene_live", "kinect")
        os.makedirs(save_dir, exist_ok=True)
        save_path = os.path.join(save_dir, f"{cfgs.frame_id:04d}.npy")
    else:
        return
    os.makedirs(os.path.dirname(save_path), exist_ok=True)
    gg.save_npy(save_path)
    print(f"[INFO] Saved dump-like grasp array to: {save_path}")


def main():
    """主流程：采集 -> 推理 -> 可选过滤 -> 输出 -> 可视化。"""
    cfgs = parse_args()
    t0 = time.time()
    net = get_net(cfgs)
    depth, color, camera = capture_frame(cfgs)
    end_points, cloud_o3d, dewarp_R = to_end_points(depth, color, camera, cfgs, dewarp=cfgs.dewarp)
    gg = infer_grasp(net, end_points)

    if dewarp_R is not None:
        inv_R_4x4 = np.eye(4)
        inv_R_4x4[:3, :3] = dewarp_R.T
        gg.transform(inv_R_4x4)

    if cfgs.collision_thresh > 0:
        mfcdetector = ModelFreeCollisionDetector(np.asarray(cloud_o3d.points), voxel_size=cfgs.voxel_size)
        collision_mask = mfcdetector.detect(gg, approach_dist=0.05, collision_thresh=cfgs.collision_thresh)
        gg = gg[~collision_mask]

    maybe_save(gg, cfgs)

    # 可视化候选：NMS + 分数排序 + topk截断
    # 与 demo_realsense_d435.py 一致：NMS + 排序 + topk 截断后可视化/打印。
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
