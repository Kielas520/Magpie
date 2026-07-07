import base64
import logging
import time
from typing import Optional

import requests

logger = logging.getLogger(__name__)


class Hunyuan3DClient:
    """Hunyuan3D Mesh Generation HTTP 客户端 (magpie_srv :18081)."""

    def __init__(self, base_url: str = "http://127.0.0.1:18081", timeout: float = 600.0):
        self.base_url = base_url.rstrip("/")
        self.timeout = timeout

    def health(self) -> bool:
        try:
            resp = requests.get(f"{self.base_url}/health", timeout=10)
            data = resp.json()
            return data.get("status") in ("healthy", "degraded")
        except Exception:
            return False

    def generate(self, rgba_bytes: bytes, seed: int = 42) -> Optional[bytes]:
        """同步生成 (阻塞直到完成, 无进度)."""
        resp = requests.post(
            f"{self.base_url}/generate",
            files={"image": ("rgba.png", rgba_bytes, "image/png")},
            data={"seed": str(seed)},
            timeout=self.timeout,
        )
        if resp.status_code == 200:
            logger.info("Hunyuan3D mesh generated (%d bytes)", len(resp.content))
            return resp.content
        logger.error("Hunyuan3D failed: status=%d, body=%s",
                     resp.status_code, resp.text[:200])
        return None

    def generate_with_progress(self, rgba_bytes: bytes, seed: int = 42,
                               poll_interval: float = 10.0) -> Optional[bytes]:
        """异步提交 + 轮询进度 (可看进度日志).

        Returns GLB bytes on success, None on failure.
        """
        # 1. 异步提交
        image_b64 = base64.b64encode(rgba_bytes).decode("utf-8")
        resp = requests.post(
            f"{self.base_url}/send",
            json={"image": image_b64, "seed": seed},
            timeout=30,
        )
        if resp.status_code != 200:
            logger.error("Hunyuan3D submit failed: %s", resp.text[:200])
            return None
        uid = resp.json().get("uid")
        if not uid:
            logger.error("Hunyuan3D submit returned no uid")
            return None

        logger.info("Hunyuan3D job submitted: uid=%s", uid)

        # 2. 轮询进度
        started = time.monotonic()
        last_log = started

        while time.monotonic() - started < self.timeout:
            s = requests.get(f"{self.base_url}/status/{uid}", timeout=10)
            if s.status_code != 200:
                time.sleep(poll_interval)
                continue

            data = s.json()
            status = data.get("status", "")
            elapsed = time.monotonic() - started

            if status == "completed":
                model_b64 = data.get("model_base64", "")
                if model_b64:
                    glb_bytes = base64.b64decode(model_b64)
                    logger.info("Hunyuan3D done in %.0fs (%d bytes)",
                                elapsed, len(glb_bytes))
                    return glb_bytes
                logger.error("Hunyuan3D completed but no model_base64")
                return None

            # 进度日志 (每 poll_interval 一次)
            if time.monotonic() - last_log >= poll_interval:
                progress = data.get("progress", "")
                msg = f"Hunyuan3D [{uid}] elapsed={elapsed:.0f}s"
                if progress:
                    msg += f" progress={progress}"
                if status:
                    msg += f" status={status}"
                logger.info(msg)
                last_log = time.monotonic()

            time.sleep(poll_interval)

        logger.error("Hunyuan3D timed out after %.0fs", self.timeout)
        return None
