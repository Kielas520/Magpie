# DEPRECATED: 此文件协议不匹配 magpie_srv (init/update/release vs register/track_one)。
# 请使用 fp_client.py 中的 FoundationPoseClient。
import json
import uuid
from pathlib import Path

import cv2
import numpy as np
import zmq


class RemoteFoundationPoseClient:
    """FoundationPose 远程推理客户端（协议兼容版）。"""

    def __init__(self, address: str, timeout_ms: int = 5000):
        self.address = address
        self.timeout_ms = timeout_ms
        self.session_id = str(uuid.uuid4())
        self.initialized = False
        self.init_pose = []
        self.bbox_corners = []

        self.context = zmq.Context.instance()
        self.socket = self.context.socket(zmq.REQ)
        self.socket.setsockopt(zmq.RCVTIMEO, timeout_ms)
        self.socket.setsockopt(zmq.SNDTIMEO, timeout_ms)
        self.socket.setsockopt(zmq.LINGER, 0)
        self.socket.connect(address)

    def close(self) -> None:
        try:
            self.socket.close(0)
        except Exception:
            pass

    @staticmethod
    def _encode_color(color_frame: np.ndarray) -> bytes:
        ok, buf = cv2.imencode(".jpg", color_frame, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
        if not ok:
            raise ValueError("彩色图编码失败")
        return buf.tobytes()

    @staticmethod
    def _encode_depth(depth_frame: np.ndarray) -> bytes:
        if depth_frame.dtype != np.uint16:
            depth_frame = depth_frame.astype(np.uint16)
        return depth_frame.tobytes()

    @staticmethod
    def _encode_file(file_path: str | Path) -> bytes:
        path = Path(file_path)
        if not path.exists():
            raise FileNotFoundError(f"mesh 文件不存在: {path}")
        with open(path, "rb") as f:
            return f.read()

    def init(
        self,
        text_prompt: str,
        cam_k: np.ndarray,
        mesh_file: str | Path,
        color_frame: np.ndarray,
        depth_frame: np.ndarray,
    ) -> tuple[bool, dict]:
        h, w = depth_frame.shape[:2]
        meta = {
            "cmd": "init",
            "session_id": self.session_id,
            "width": int(w),
            "height": int(h),
            "text_prompt": text_prompt,
            "cam_K": np.asarray(cam_k).tolist(),
        }

        try:
            mesh_bytes = self._encode_file(mesh_file)
            color_bytes = self._encode_color(color_frame)
            depth_bytes = self._encode_depth(depth_frame)
        except Exception as exc:
            return False, {"status": "error", "msg": str(exc)}

        try:
            self.socket.send_multipart(
                [json.dumps(meta).encode("utf-8"), mesh_bytes, color_bytes, depth_bytes]
            )
            reply = self.socket.recv_json()
        except zmq.error.Again:
            return False, {"status": "error", "msg": "zmq timeout"}
        except Exception as exc:
            return False, {"status": "error", "msg": str(exc)}

        if isinstance(reply, dict) and reply.get("status") == "ok":
            self.initialized = True
            self.init_pose = reply.get("pose", [])
            self.bbox_corners = reply.get("bbox", [])
            return True, reply
        return False, reply if isinstance(reply, dict) else {"status": "error", "msg": str(reply)}

    def update(
        self, color_frame: np.ndarray, depth_frame: np.ndarray
    ) -> tuple[bool, tuple | None, dict]:
        if not self.initialized:
            return False, None, {"status": "error", "msg": "tracker not initialized"}

        h, w = depth_frame.shape[:2]
        meta = {"cmd": "update", "session_id": self.session_id, "width": int(w), "height": int(h)}
        try:
            color_bytes = self._encode_color(color_frame)
            depth_bytes = self._encode_depth(depth_frame)
        except Exception as exc:
            return False, None, {"status": "error", "msg": str(exc)}

        try:
            self.socket.send_multipart([json.dumps(meta).encode("utf-8"), color_bytes, depth_bytes])
            reply = self.socket.recv_json()
        except zmq.error.Again:
            return False, None, {"status": "error", "msg": "zmq timeout"}
        except Exception as exc:
            return False, None, {"status": "error", "msg": str(exc)}

        if isinstance(reply, dict) and reply.get("status") == "ok":
            pose = reply.get("pose")
            if isinstance(pose, (list, tuple)) and len(pose) == 16:
                return True, tuple(pose), reply
            return False, None, {"status": "error", "msg": f"非法 pose: {pose}"}

        return False, None, reply if isinstance(reply, dict) else {"status": "error", "msg": str(reply)}

    def release(self) -> tuple[bool, dict]:
        meta = {"cmd": "release", "session_id": self.session_id}
        try:
            self.socket.send_json(meta)
            reply = self.socket.recv_json()
        except zmq.error.Again:
            return False, {"status": "error", "msg": "zmq timeout"}
        except Exception as exc:
            return False, {"status": "error", "msg": str(exc)}
        ok = isinstance(reply, dict) and reply.get("status") == "ok"
        if ok:
            self.initialized = False
        return ok, reply if isinstance(reply, dict) else {"status": "error", "msg": str(reply)}

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc, tb):
        if self.initialized:
            try:
                self.release()
            except Exception:
                pass
        self.close()
