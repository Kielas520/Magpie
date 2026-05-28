import json
import uuid

import zmq
import cv2


class RemoteTracker:
    """ZMQ client for remote pytracking server."""

    def __init__(self, address="tcp://192.168.1.90:5555", logger=None):
        self.context = zmq.Context()
        self.socket = self.context.socket(zmq.REQ)
        self.socket.connect(address)
        self.initialized = False
        self.session_id = str(uuid.uuid4())
        self._logger = logger

        self._log(f"连接到 {address}, Session ID: {self.session_id}")

    def _log(self, msg, level="info"):
        if self._logger:
            getattr(self._logger, level)(msg)

    def _encode_frame(self, frame):
        _, buf = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
        return buf.tobytes()

    def init(self, frame, bbox):
        """Initialize tracker with frame and bbox [x, y, w, h] in pixel coords."""
        self._log(f"init: frame.shape={frame.shape}, bbox={bbox}")

        meta = {"cmd": "init", "bbox": list(bbox), "session_id": self.session_id}
        frame_bytes = self._encode_frame(frame)

        self.socket.send_multipart([json.dumps(meta).encode("utf-8"), frame_bytes])
        reply = self.socket.recv_json()

        if isinstance(reply, dict) and reply.get("status") == "ok":
            self.initialized = True
            self._log(f"tracker 初始化成功: {reply}")
            return True
        else:
            self._log(f"tracker 初始化失败: {reply}", level="error")
            return False

    def update(self, frame):
        """Send frame for tracking update. Returns (success, bbox) where bbox is [x,y,w,h]."""
        if not self.initialized:
            raise RuntimeError("Tracker not initialized. Call init() first.")

        meta = {"cmd": "update", "session_id": self.session_id}
        frame_bytes = self._encode_frame(frame)
        self.socket.send_multipart([json.dumps(meta).encode("utf-8"), frame_bytes])
        reply = self.socket.recv_json()

        if isinstance(reply, dict) and reply.get("status") == "ok":
            bbox = reply.get("bbox")
            if isinstance(bbox, (list, tuple)) and len(bbox) == 4:
                return True, list(bbox)
            else:
                self._log(f"bbox 格式错误: {bbox}", level="error")
                return False, None
        else:
            return False, None

    def release(self):
        """Release remote tracker resources."""
        meta = {"cmd": "release", "session_id": self.session_id}
        self.socket.send_json(meta)
        reply = self.socket.recv_json()

        if isinstance(reply, dict) and reply.get("status") == "ok":
            self.initialized = False
            self._log("tracker 已释放")
            return True
        else:
            self._log("tracker 释放失败", level="error")
            return False

    def destroy(self):
        """Close ZMQ socket and context."""
        self.socket.close()
        self.context.term()
