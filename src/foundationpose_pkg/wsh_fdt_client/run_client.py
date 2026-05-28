import argparse
import sys
from pathlib import Path

import cv2
from looptick import LoopTick


CURRENT_FILE = Path(__file__).resolve()
PROJECT_ROOT = CURRENT_FILE.parents[2]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from logger import logger
from rgbd_cam import OrbbecRGBDCamera
from vis import draw_3d_box_client

from scripts.wsh_fdt_client.remote_client import RemoteFoundationPoseClient


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="本机采集RGB-D，远程调用 FoundationPose 服务端推理。"
    )
    parser.add_argument("--server", default="tcp://127.0.0.1:5555", help="服务端地址")
    parser.add_argument("--prompt", required=True, help="文本提示词")
    parser.add_argument("--mesh", required=True, help="mesh 文件路径（.obj）")
    parser.add_argument("--device-index", type=int, default=0, help="Orbbec 设备索引")
    parser.add_argument("--show", action="store_true", help="显示可视化窗口")
    parser.add_argument("--timeout-ms", type=int, default=5000, help="ZMQ 收发超时（毫秒）")
    parser.add_argument("--color-width", type=int, default=1280)
    parser.add_argument("--color-height", type=int, default=720)
    parser.add_argument("--color-fps", type=int, default=30)
    parser.add_argument("--depth-width", type=int, default=1280)
    parser.add_argument("--depth-height", type=int, default=800)
    parser.add_argument("--depth-fps", type=int, default=30)
    return parser


def main() -> int:
    args = build_parser().parse_args()
    mesh_path = Path(args.mesh).expanduser().resolve()
    if not mesh_path.exists():
        logger.error(f"mesh 不存在: {mesh_path}")
        return 2

    cam = OrbbecRGBDCamera(
        color_width=args.color_width,
        color_height=args.color_height,
        color_fps=args.color_fps,
        depth_width=args.depth_width,
        depth_height=args.depth_height,
        depth_fps=args.depth_fps,
        device_index=args.device_index,
    )

    loop = LoopTick()
    init_done = False
    last_error = ""

    client = RemoteFoundationPoseClient(address=args.server, timeout_ms=args.timeout_ms)
    logger.info(f"连接服务端: {args.server}")
    logger.info(f"Session ID: {client.session_id}")

    try:
        cam.start()
        cam_k = cam.get_intrinsic()
        if cam_k is None:
            logger.error("无法读取相机内参")
            return 3

        while True:
            color_img, depth_img, _ = cam.get_frames()
            if color_img is None or depth_img is None:
                continue

            if not init_done:
                ok, reply = client.init(
                    text_prompt=args.prompt,
                    cam_k=cam_k,
                    mesh_file=mesh_path,
                    color_frame=color_img,
                    depth_frame=depth_img,
                )
                if ok:
                    init_done = True
                    logger.success("初始化成功")
                else:
                    msg = reply.get("msg", str(reply))
                    if msg != last_error:
                        logger.error(f"初始化失败: {msg}")
                        last_error = msg
                    continue

            ok, pose, reply = client.update(color_img, depth_img)
            ns = loop.tick()
            hz = 1 / ((ns * loop.NS2SEC) if ns > 0.01 else 0.01)

            if ok and pose is not None:
                if args.show:
                    color_img = draw_3d_box_client(color_img, pose, cam_k, client.bbox_corners)
                    cv2.putText(
                        color_img,
                        f"{hz:.2f} Hz",
                        (20, 40),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        1.0,
                        (0, 255, 0),
                        2,
                    )
                    cv2.imshow("RemoteFoundationPose", color_img)
            else:
                msg = reply.get("msg", str(reply))
                if msg != last_error:
                    logger.warning(f"更新失败: {msg}")
                    last_error = msg

            if args.show:
                key = cv2.waitKey(1) & 0xFF
                if key == ord("q") or key == 27:
                    break

    except KeyboardInterrupt:
        logger.info("收到中断，准备退出")
    except Exception as exc:
        logger.exception(f"运行异常: {exc}")
        return 1
    finally:
        try:
            if client.initialized:
                ok, reply = client.release()
                if ok:
                    logger.info("远程会话已释放")
                else:
                    logger.warning(f"远程会话释放失败: {reply}")
        except Exception as exc:
            logger.warning(f"释放会话异常: {exc}")
        client.close()
        cam.stop()
        cv2.destroyAllWindows()

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
