import base64
import json
import logging
import time
from io import BytesIO
from typing import Optional

import numpy as np
import zmq
from PIL import Image

logger = logging.getLogger(__name__)


class ServiceError(Exception):
    pass


class FoundationPoseClient:
    """FoundationPose ZMQ REQ/REP 客户端，匹配 magpie_srv API。

    magpie_srv 服务端命令:
      - ping:         健康检查
      - register:     首帧注册 (session_id, mesh_path, K, rgb, depth, mask)
      - track_one:    逐帧跟踪
      - track_seq:    带丢失检测的跟踪 (返回 quality/lost/reason)
      - reset:        清除会话
      - preload_mesh: 预加载 mesh

    数据编码:
      - rgb:   BGR uint8 → JPEG → base64 string
      - depth: uint16 mm → raw bytes → base64 string
      - mask:  uint8 (0/1) → 0/255 PNG → base64 string
      - K:     3x3 float → JSON nested list
      - pose:  4x4 float → JSON nested list
    """

    def __init__(self, address: str = "tcp://127.0.0.1:5555", timeout_ms: int = 15000):
        self.address = address
        self._ctx = zmq.Context()
        self._sock: Optional[zmq.Socket] = None
        self._sock_timeout_ms = timeout_ms
        self._last_timing: dict = {}
        self._connect()

    def _connect(self) -> None:
        if self._sock is not None:
            try:
                self._sock.close(0)
            except Exception:
                pass
        self._sock = self._ctx.socket(zmq.REQ)
        self._sock.setsockopt(zmq.RCVTIMEO, self._sock_timeout_ms)
        self._sock.setsockopt(zmq.SNDTIMEO, 3000)
        self._sock.setsockopt(zmq.LINGER, 0)
        self._sock.connect(self.address)

    def close(self) -> None:
        if self._sock is not None:
            try:
                self._sock.close(0)
            except Exception:
                pass
            self._sock = None
        try:
            self._ctx.destroy(linger=0)
        except Exception:
            pass

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc, tb):
        self.close()

    def _send_recv(self, msg: dict, timeout_ms: Optional[int] = None) -> dict:
        if self._sock is None:
            raise ServiceError("socket closed")
        if timeout_ms is not None:
            self._sock.setsockopt(zmq.RCVTIMEO, timeout_ms)
        try:
            self._sock.send_string(json.dumps(msg, default=str))
            raw = self._sock.recv_string()
            return json.loads(raw)
        except zmq.error.Again:
            self._connect()  # re-create socket on timeout (REQ state corrupted)
            raise TimeoutError(f"ZMQ recv timeout for cmd={msg.get('cmd', '?')}")
        except Exception:
            self._connect()  # re-create socket on any error
            raise
        finally:
            if timeout_ms is not None:
                self._sock.setsockopt(zmq.RCVTIMEO, self._sock_timeout_ms)

    def _check_ok(self, resp: dict, cmd: str) -> dict:
        if resp.get("status") != "ok":
            raise ServiceError(f"{cmd} failed: {resp.get('error', 'unknown')}")
        return resp

    # --------------- 编码工具 ---------------

    @staticmethod
    def encode_rgb(image_bgr: np.ndarray, quality: int = 95) -> str:
        img = Image.fromarray(image_bgr[..., ::-1].astype(np.uint8))
        buf = BytesIO()
        img.save(buf, format="JPEG", quality=quality)
        return base64.b64encode(buf.getvalue()).decode("utf-8")

    @staticmethod
    def encode_depth(depth_mm: np.ndarray) -> str:
        if depth_mm.dtype != np.uint16:
            depth_mm = depth_mm.astype(np.uint16)
        img = Image.fromarray(depth_mm, mode='I;16')
        buf = BytesIO()
        img.save(buf, format="PNG")
        return base64.b64encode(buf.getvalue()).decode("utf-8")

    @staticmethod
    def encode_mask(mask: np.ndarray) -> str:
        mask_img = Image.fromarray((mask.astype(np.uint8)) * 255, mode="L")
        buf = BytesIO()
        mask_img.save(buf, format="PNG")
        return base64.b64encode(buf.getvalue()).decode("utf-8")

    @staticmethod
    def encode_mesh(mesh_path: str) -> str:
        with open(mesh_path, 'rb') as f:
            return base64.b64encode(f.read()).decode('utf-8')

    @staticmethod
    def encode_K(K: np.ndarray) -> list:
        return K.tolist()

    @staticmethod
    def encode_pose(pose: np.ndarray) -> list:
        return pose.tolist()

    @staticmethod
    def decode_pose(raw: list) -> np.ndarray:
        return np.array(raw, dtype=np.float64)

    # --------------- 命令 ---------------

    def ping(self) -> bool:
        resp = self._send_recv({"cmd": "ping"}, timeout_ms=3000)
        return resp.get("status") == "ok"

    def register(
        self,
        session_id: str,
        mesh_path: str,
        K: np.ndarray,
        rgb: np.ndarray,
        depth_mm: np.ndarray,
        mask: np.ndarray,
        register_iterations: int = 10,
    ) -> tuple[np.ndarray, list]:
        msg = {
            "cmd": "register",
            "session_id": session_id,
            "mesh_path": mesh_path,
            "mesh_data": self.encode_mesh(mesh_path),
            "K": self.encode_K(K),
            "rgb": self.encode_rgb(rgb),
            "depth": self.encode_depth(depth_mm),
            "depth_h": depth_mm.shape[0],
            "depth_w": depth_mm.shape[1],
            "mask": self.encode_mask(mask),
            "register_iterations": register_iterations,
        }
        resp = self._check_ok(self._send_recv(msg), "register")
        return self.decode_pose(resp["pose"]), resp.get("bbox", None)

    def track_one(
        self,
        session_id: str,
        K: np.ndarray,
        rgb: np.ndarray,
        depth_mm: np.ndarray,
        init_pose: Optional[np.ndarray] = None,
    ) -> np.ndarray:
        t0 = time.perf_counter()
        msg = {
            "cmd": "track_one",
            "session_id": session_id,
            "K": self.encode_K(K),
            "rgb": self.encode_rgb(rgb),
            "depth": self.encode_depth(depth_mm),
            "depth_h": depth_mm.shape[0],
            "depth_w": depth_mm.shape[1],
        }
        if init_pose is not None:
            msg["init_pose"] = self.encode_pose(init_pose)
        t_encode = time.perf_counter() - t0
        resp = self._check_ok(self._send_recv(msg, timeout_ms=5000), "track_one")
        t_total = time.perf_counter() - t0
        self._last_timing = {
            "encode_ms": t_encode * 1000,
            "zmq_ms": (t_total - t_encode) * 1000,
            "total_ms": t_total * 1000,
        }
        return self.decode_pose(resp["pose"])

    def track_seq(
        self,
        session_id: str,
        K: np.ndarray,
        rgb: np.ndarray,
        depth_mm: np.ndarray,
        mask: Optional[np.ndarray] = None,
    ) -> dict:
        msg = {
            "cmd": "track_seq",
            "session_id": session_id,
            "K": self.encode_K(K),
            "rgb": self.encode_rgb(rgb),
            "depth": self.encode_depth(depth_mm),
            "depth_h": depth_mm.shape[0],
            "depth_w": depth_mm.shape[1],
        }
        if mask is not None:
            msg["mask"] = self.encode_mask(mask)
        resp = self._check_ok(self._send_recv(msg, timeout_ms=5000), "track_seq")
        return {
            "pose": self.decode_pose(resp["pose"]),
            "quality": resp.get("quality", {}),
            "lost": resp.get("lost", False),
            "reason": resp.get("reason", ""),
        }

    def reset(self, session_id: str) -> bool:
        resp = self._send_recv({"cmd": "reset", "session_id": session_id}, timeout_ms=3000)
        try:
            self._check_ok(resp, "reset")
            return True
        except ServiceError:
            return False

    def preload_mesh(self, mesh_path: str) -> bool:
        resp = self._send_recv({"cmd": "preload_mesh", "mesh_path": mesh_path, "mesh_data": self.encode_mesh(mesh_path)}, timeout_ms=10000)
        try:
            self._check_ok(resp, "preload_mesh")
            return True
        except ServiceError:
            return False
