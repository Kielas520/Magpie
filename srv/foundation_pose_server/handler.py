import logging

import numpy as np

from .codec import decode_rgb, decode_depth, decode_mask, decode_K, decode_pose, encode_pose
from .schema import ok_response, error_response
from .session import SessionManager

logger = logging.getLogger(__name__)


class Handler:
    def __init__(self, manager: SessionManager, config: dict):
        self.manager = manager
        self.config = config

    def dispatch(self, msg: dict) -> dict:
        cmd = msg.get("cmd", "")
        try:
            if cmd == "ping":
                return {"status": "ok"}
            elif cmd == "register":
                return self._register(msg)
            elif cmd == "track_one":
                return self._track_one(msg)
            elif cmd == "track_seq":
                return self._track_seq(msg)
            elif cmd == "reset":
                return self._reset(msg)
            elif cmd == "preload_mesh":
                return self._preload_mesh(msg)
            else:
                return error_response(f"unknown command: {cmd}")
        except Exception as e:
            logger.exception("command %s failed", cmd)
            return error_response(str(e))

    def _register(self, msg: dict) -> dict:
        sid = msg["session_id"]
        rgb = decode_rgb(msg["rgb"])
        depth_shape = (msg.get("depth_h", rgb.shape[0]), msg.get("depth_w", rgb.shape[1]))
        depth = decode_depth(msg["depth"], depth_shape)
        mask = decode_mask(msg["mask"])
        K = decode_K(msg["K"])
        mesh_data = msg.get("mesh_data")

        pose, bbox = self.manager.register(sid, msg["mesh_path"], rgb, depth, mask, K, self.config, mesh_data=mesh_data)
        return ok_response(pose=encode_pose(pose), bbox=bbox)

    def _track_one(self, msg: dict) -> dict:
        sid = msg["session_id"]
        rgb = decode_rgb(msg["rgb"])
        depth_shape = (msg.get("depth_h", rgb.shape[0]), msg.get("depth_w", rgb.shape[1]))
        depth = decode_depth(msg["depth"], depth_shape)
        K = decode_K(msg["K"]) if "K" in msg else None

        init_pose_data = msg.get("init_pose")
        init_pose = decode_pose(init_pose_data) if init_pose_data else None

        pose = self.manager.track_one(sid, rgb, depth, K, init_pose)
        return ok_response(pose=encode_pose(pose))

    def _track_seq(self, msg: dict) -> dict:
        sid = msg["session_id"]
        rgb = decode_rgb(msg["rgb"])
        depth_shape = (msg.get("depth_h", rgb.shape[0]), msg.get("depth_w", rgb.shape[1]))
        depth = decode_depth(msg["depth"], depth_shape)
        K = decode_K(msg["K"]) if "K" in msg else None

        mask = None
        if "mask" in msg and msg["mask"]:
            mask = decode_mask(msg["mask"])

        result = self.manager.track_seq(sid, rgb, depth, K, mask)
        return ok_response(
            pose=encode_pose(result["pose"]),
            quality=result["quality"],
            lost=result["lost"],
            reason=result["reason"],
        )

    def _reset(self, msg: dict) -> dict:
        self.manager.reset(msg["session_id"])
        return ok_response()

    def _preload_mesh(self, msg: dict) -> dict:
        mesh_data = msg.get("mesh_data")
        self.manager.preload_mesh(msg["mesh_path"], mesh_data=mesh_data)
        return ok_response()
