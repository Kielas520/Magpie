# DEPRECATED: 此文件使用 PUSH/SUB 双通道协议，不匹配 magpie_srv 的 REQ/REP 单通道。
# 请使用 fp_client.py 中的 FoundationPoseClient。
import zmq
import threading
import uuid
import cv2
import json

class FoundationPoseBridge:
    def __init__(self, push_addr: str, sub_addr: str):
        self.push_addr = push_addr
        self.sub_addr = sub_addr
        self.context = zmq.Context()
        self.push_socket = self.context.socket(zmq.PUSH)
        self.sub_socket = self.context.socket(zmq.SUB)
        self.sub_socket.setsockopt_string(zmq.SUBSCRIBE, "")
        self.sub_socket.setsockopt(zmq.RCVTIMEO, 100)
        self.results = []
        self._stop_event = threading.Event()
        self._recv_thread = None

    def start(self):
        self.push_socket.connect(self.push_addr)
        self.sub_socket.connect(self.sub_addr)
        self._recv_thread = threading.Thread(target=self._receive_loop, daemon=True)
        self._recv_thread.start()

    def _receive_loop(self):
        while not self._stop_event.is_set():
            try:
                msg = self.sub_socket.recv_multipart()
                if len(msg) >= 1:
                    meta = json.loads(msg[0].decode('utf-8'))
                    self.results.append(meta)
            except zmq.Again:
                pass
            except Exception:
                pass

    def send_register(self, frame_id, object_name, K, rgb_jpeg, depth_raw, bbox=None):
        meta = {
            "type": "register",
            "frame_id": frame_id,
            "object_name": object_name,
            "K": K.tolist() if hasattr(K, 'tolist') else K,
            "bbox": bbox
        }
        self.push_socket.send_multipart([
            json.dumps(meta).encode('utf-8'),
            rgb_jpeg,
            depth_raw
        ])

    def send_track(self, frame_id, object_name, K, rgb_jpeg, depth_raw):
        meta = {
            "type": "track",
            "frame_id": frame_id,
            "object_name": object_name,
            "K": K.tolist() if hasattr(K, 'tolist') else K
        }
        self.push_socket.send_multipart([
            json.dumps(meta).encode('utf-8'),
            rgb_jpeg,
            depth_raw
        ])

    def send_reset(self, frame_id, object_name, K):
        pass

    def receive(self, timeout_ms=10):
        if self.results:
            return self.results.pop(0)
        return None

    def close(self):
        self._stop_event.set()
        if self._recv_thread:
            self._recv_thread.join()
        self.push_socket.close()
        self.sub_socket.close()
        self.context.term()
