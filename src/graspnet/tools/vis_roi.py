"""Kinect ROI 可视化工具。

用途：交互式选择工作区 ROI，用于 --roi x1,y1,x2,y2 参数。
同时显示相机相对于桌面的倾角，辅助调整相机姿态。

操作：
  - 鼠标拖拽画矩形选区（左上→右下）
  - 滚轮调整线宽，便于确定边界
  - r      重置选区
  - c      重新采集一帧
  - q/ESC  退出并打印最终 ROI
  - 回车    打印当前 ROI
"""

import argparse
import os
import sys
import time

import cv2
import numpy as np
import open3d as o3d

ROOT_DIR = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, ROOT_DIR)

# 全局状态
rect_start = None         # (x, y) 拖拽起点
rect_end = None           # (x, y) 拖拽终点
drawing = False           # 正在拖拽
current_roi = None        # (x1,y1,x2,y2) 已确认的选区
frame = None              # 当前帧 RGB (0-1)
frame_bgr = None          # 当前帧 BGR (0-255)
frame_w, frame_h = 0, 0   # 图像尺寸
show_help = True          # 显示帮助文字
line_thickness = 1        # 矩形线宽
roi_color = (0, 255, 0)   # 选区颜色 BGR
tilt_pitch = None         # 相机俯仰角（度），正=俯视
tilt_roll = None          # 相机滚转角（度）
tilt_depth = None         # 用于计算倾角的深度图（uint16）


def parse_args():
    parser = argparse.ArgumentParser(description="Kinect ROI 可视化工具")
    parser.add_argument("--serial", default="000008613612", help="Kinect 序列号")
    parser.add_argument("--device_id", type=int, default=0, help="设备索引")
    parser.add_argument("--color_resolution", default="720p",
                        choices=["720p", "1080p", "1536p", "2160p", "3072p"])
    parser.add_argument("--depth_mode", default="nfov_unbinned",
                        choices=["nfov_2x2binned", "nfov_unbinned", "wfov_2x2binned", "wfov_unbinned"])
    parser.add_argument("--fps", type=int, default=30, choices=[5, 15, 30])
    parser.add_argument("--aligned", action="store_true", default=True, help="深度对齐彩色（默认开启）")
    parser.add_argument("--roi", default="", help="预设 ROI (x1,y1,x2,y2)，在此基础调整")
    return parser.parse_args()


def capture_frame(cfgs):
    from pyk4a import Config, PyK4A, ColorResolution, DepthMode, FPS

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

    for attempt in range(1, 4):
        k4a = PyK4A(config=config, device_id=cfgs.device_id)
        try:
            k4a.start()
            actual_serial = getattr(k4a, "serial", "") or getattr(k4a, "device_serial_number", "")
            if actual_serial and cfgs.serial and actual_serial != cfgs.serial:
                raise RuntimeError(f"序列号不匹配: got {actual_serial}, expected {cfgs.serial}")
            if actual_serial:
                print(f"[INFO] Kinect serial: {actual_serial}")

            deadline = time.time() + 20.0
            while time.time() < deadline:
                cap = k4a.get_capture()
                if cap is None:
                    continue
                depth_frame = cap.transformed_depth if cfgs.aligned else cap.depth
                color_frame = cap.color
                if depth_frame is not None and color_frame is not None:
                    color_bgr = color_frame[:, :, :3]
                    color_rgb = color_bgr[:, :, ::-1].astype(np.float32) / 255.0
                    # 获取内参
                    try:
                        from pyk4a.calibration import CalibrationType
                        calib = k4a.calibration
                        cam_type = CalibrationType.COLOR if cfgs.aligned else CalibrationType.DEPTH
                        matrix = calib.get_camera_matrix(cam_type)
                        intr = (float(matrix[0, 0]), float(matrix[1, 1]),
                                float(matrix[0, 2]), float(matrix[1, 2]))
                    except Exception:
                        intr = None
                    return color_rgb, color_bgr, depth_frame, intr, k4a
                time.sleep(0.02)
            raise RuntimeError("20s 内未采到同步帧")
        except Exception as e:
            print(f"[WARN] 采集尝试 {attempt}/3 失败: {e}")
            time.sleep(1.0)
        finally:
            try:
                k4a.stop()
            except Exception:
                pass
    raise RuntimeError("Kinect 采集失败")


def compute_tilt(depth, fx, fy, cx, cy, depth_scale=1000.0, step=4):
    """从深度图计算相机相对于桌面平面的倾角。

    返回 (pitch_deg, roll_deg): pitch=俯仰角, roll=滚转角。
    正 pitch 表示相机俯视（镜头朝下）。
    """
    h, w = depth.shape
    # 稀疏采样降低计算量
    ys = np.arange(0, h, step)
    xs = np.arange(0, w, step)
    xv, yv = np.meshgrid(xs, ys)
    xv, yv = xv.ravel(), yv.ravel()
    zv = depth[ys[:, None], xs].ravel() / depth_scale
    valid = (zv > 0.1) & (zv < 3.0)
    xv, yv, zv = xv[valid], yv[valid], zv[valid]
    if len(xv) < 500:
        return None, None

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

    # pitch: normal 与 Z 轴的夹角
    pitch = np.degrees(np.arccos(normal[2]))
    # roll: normal 在 XY 平面的投影偏离 Y=0 的角度
    roll = np.degrees(np.arctan2(normal[1], normal[0])) if normal[2] < 0.99 else 0.0
    return pitch, roll


def clamp_roi(x1, y1, x2, y2, w, h):
    x1 = max(0, min(x1, w - 1))
    y1 = max(0, min(y1, h - 1))
    x2 = max(x1 + 1, min(x2, w))
    y2 = max(y1 + 1, min(y2, h))
    return x1, y1, x2, y2


def mouse_callback(event, x, y, flags, param):
    global rect_start, rect_end, drawing, current_roi, roi_color, line_thickness, frame_w, frame_h

    if x < 0 or x >= frame_w or y < 0 or y >= frame_h:
        return

    if event == cv2.EVENT_LBUTTONDOWN:
        drawing = True
        rect_start = (x, y)
        rect_end = (x, y)
        current_roi = None

    elif event == cv2.EVENT_MOUSEMOVE:
        if drawing:
            rect_end = (x, y)

    elif event == cv2.EVENT_LBUTTONUP:
        drawing = False
        rect_end = (x, y)
        if rect_start is not None and rect_end is not None:
            x1, y1 = rect_start
            x2, y2 = rect_end
            if x1 > x2:
                x1, x2 = x2, x1
            if y1 > y2:
                y1, y2 = y2, y1
            x1, y1, x2, y2 = clamp_roi(x1, y1, x2, y2, frame_w, frame_h)
            current_roi = (x1, y1, x2, y2)
            rect_start = None
            rect_end = None

    elif event == cv2.EVENT_MOUSEWHEEL:
        if flags > 0:
            line_thickness = min(10, line_thickness + 1)
        else:
            line_thickness = max(1, line_thickness - 1)


def draw_frame():
    global frame_bgr, current_roi, rect_start, rect_end, drawing, show_help
    global roi_color, line_thickness, frame_w, frame_h
    global tilt_pitch, tilt_roll

    if frame_bgr is None:
        return

    vis = frame_bgr.copy()
    h, w = vis.shape[:2]
    frame_w, frame_h = w, h

    overlay = vis.copy()

    # 已确认的选区
    if current_roi is not None:
        x1, y1, x2, y2 = current_roi
        cv2.rectangle(vis, (x1, y1), (x2, y2), roi_color, line_thickness)
        cx, cy = (x1 + x2) // 2, (y1 + y2) // 2
        cv2.putText(vis, f"ROI: {x1},{y1},{x2},{y2}", (x1, max(y1 - 8, 15)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, roi_color, 1, cv2.LINE_AA)
        alpha = 0.15
        cv2.rectangle(overlay, (x1, y1), (x2, y2), roi_color, -1)
        vis = cv2.addWeighted(overlay, alpha, vis, 1 - alpha, 0)

    # 正在拖拽的选区
    if drawing and rect_start is not None and rect_end is not None:
        x1, y1 = rect_start
        x2, y2 = rect_end
        cv2.rectangle(vis, (x1, y1), (x2, y2), (0, 200, 255), 1)

    # 十字参考线
    if current_roi is None and not drawing:
        cv2.line(vis, (w // 2, 0), (w // 2, h), (40, 40, 40), 1)
        cv2.line(vis, (0, h // 2), (w, h // 2), (40, 40, 40), 1)

    # 相机倾角（左上角）
    if tilt_pitch is not None:
        status = "|" if tilt_pitch < 10 else ("~" if tilt_pitch < 25 else "!")
        color = (0, 255, 0) if tilt_pitch < 10 else (0, 220, 255) if tilt_pitch < 25 else (0, 100, 255)
        lines = [
            f"tilt: pitch={tilt_pitch:.1f}deg  roll={tilt_roll:.1f}deg  {status}",
            "(pitch<10=垂直  10-25=轻微倾斜  >25=明显倾斜)",
        ]
        for i, text in enumerate(lines):
            cv2.putText(vis, text, (8, 22 + i * 18),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, color, 1, cv2.LINE_AA)

    # 帮助文字
    if show_help:
        lines = [
            "MOUSE: drag to select ROI",
            "r: reset  c: recapture",
            "ENTER: print ROI  q/ESC: quit",
            f"thickness: {line_thickness}  res: {w}x{h}",
        ]
        for i, text in enumerate(lines):
            cv2.putText(vis, text, (8, h - 80 + i * 18),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, (200, 200, 200), 1, cv2.LINE_AA)

    cv2.imshow("ROI Selector", vis)


def main():
    global frame, frame_bgr, current_roi, drawing, rect_start, rect_end
    global show_help, line_thickness, frame_w, frame_h
    global tilt_pitch, tilt_roll

    cfgs = parse_args()

    # 预设 ROI
    if cfgs.roi:
        vals = [int(v.strip()) for v in cfgs.roi.split(",")]
        if len(vals) == 4:
            current_roi = tuple(vals)
            print(f"[INFO] 预设 ROI: {current_roi}")

    print("[INFO] 正在连接 Kinect...")
    try:
        color_rgb, color_bgr, depth, intr, _k4a = capture_frame(cfgs)
    except (ImportError, RuntimeError) as e:
        print(f"[FAIL] {e}")
        sys.exit(1)

    if intr is not None:
        fx, fy, cx, cy = intr
        tilt_pitch, tilt_roll = compute_tilt(depth, fx, fy, cx, cy)
        if tilt_pitch is not None:
            print(f"[INFO] 相机倾角: pitch={tilt_pitch:.1f}deg  roll={tilt_roll:.1f}deg")
    else:
        print("[WARN] 无法获取相机内参，跳过倾角计算")

    frame = color_rgb
    frame_bgr = color_bgr
    frame_h, frame_w = frame_bgr.shape[:2]
    print(f"[INFO] 分辨率: {frame_w}x{frame_h}")
    print("[INFO] 鼠标拖拽画 ROI，按 q/ESC 退出并打印 --roi 参数")

    cv2.namedWindow("ROI Selector", cv2.WINDOW_NORMAL)
    cv2.resizeWindow("ROI Selector", min(frame_w, 1280), min(frame_h, 720))
    cv2.setMouseCallback("ROI Selector", mouse_callback)

    while True:
        draw_frame()
        key = cv2.waitKey(20) & 0xFF

        if key == 27 or key == ord("q"):  # ESC / q
            break
        elif key == ord("r"):  # reset
            current_roi = None
            rect_start = None
            rect_end = None
            drawing = False
        elif key == ord("c"):  # recapture
            print("[INFO] 重新采集...")
            try:
                color_rgb, color_bgr, depth, intr, _k4a = capture_frame(cfgs)
                frame = color_rgb
                frame_bgr = color_bgr
                frame_h, frame_w = frame_bgr.shape[:2]
                current_roi = None
                rect_start = None
                rect_end = None
                drawing = False
                if intr is not None:
                    fx, fy, cx, cy = intr
                    tilt_pitch, tilt_roll = compute_tilt(depth, fx, fy, cx, cy)
                    if tilt_pitch is not None:
                        print(f"[INFO] 相机倾角: pitch={tilt_pitch:.1f}deg  roll={tilt_roll:.1f}deg")
            except Exception as e:
                print(f"[WARN] 采集失败: {e}")
        elif key == ord("h"):
            show_help = not show_help
        elif key == 13:  # Enter
            if current_roi is not None:
                x1, y1, x2, y2 = current_roi
                print(f"[ROI] --roi {x1},{y1},{x2},{y2}")
            else:
                print("[INFO] 未选择 ROI，请先拖拽选区")

    cv2.destroyAllWindows()

    if current_roi is not None:
        x1, y1, x2, y2 = current_roi
        print(f"\n--roi {x1},{y1},{x2},{y2}")
    else:
        print(f"\n# 全图 (分辨率 {frame_w}x{frame_h})")
        print(f"--roi 0,0,{frame_w},{frame_h}")


if __name__ == "__main__":
    main()
