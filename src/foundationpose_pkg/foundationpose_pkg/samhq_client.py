import base64
import io
import json
import logging
from typing import Optional

import numpy as np
import requests
from PIL import Image

logger = logging.getLogger(__name__)


class SamHqClient:
    """SAM-HQ 分割服务 HTTP 客户端，匹配 magpie_srv SAM-HQ API。

    端点:
      POST /segment  multipart/form-data: image(文件) + bbox_xywh(JSON string)
      GET  /health   健康检查

    mask 编码: 0/255 PNG → base64 string (服务端返回)
    """

    def __init__(self, base_url: str = "http://127.0.0.1:9003", timeout: float = 10.0):
        self.base_url = base_url.rstrip("/")
        self.timeout = timeout

    def health(self) -> bool:
        try:
            resp = requests.get(f"{self.base_url}/health", timeout=self.timeout)
            return resp.json().get("status") == "ok"
        except Exception:
            return False

    def segment(self, image_bgr: np.ndarray, bbox_xywh: list | tuple) -> np.ndarray:
        buf = io.BytesIO()
        Image.fromarray(image_bgr[..., ::-1].astype(np.uint8)).save(buf, format="JPEG")
        jpeg_bytes = buf.getvalue()

        resp = requests.post(
            f"{self.base_url}/segment",
            files={"image": ("image.jpg", jpeg_bytes, "image/jpeg")},
            data={"bbox_xywh": json.dumps(list(bbox_xywh))},
            timeout=self.timeout,
        )
        data = resp.json()
        if data.get("status") != "ok":
            raise RuntimeError(f"SAM-HQ segment failed: {data.get('error', 'unknown')}")

        raw = base64.b64decode(data["mask"])
        mask_img = np.array(Image.open(io.BytesIO(raw)).convert("L"))
        return (mask_img > 128).astype(np.uint8)
