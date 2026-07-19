import base64
from io import BytesIO

import numpy as np
from PIL import Image


def decode_rgb(b64: str) -> np.ndarray:
    data = base64.b64decode(b64)
    return np.array(Image.open(BytesIO(data)).convert("RGB"))


def encode_rgb(image: np.ndarray, quality: int = 95) -> str:
    img = Image.fromarray(image.astype(np.uint8))
    buf = BytesIO()
    img.save(buf, format="JPEG", quality=quality)
    return base64.b64encode(buf.getvalue()).decode("utf-8")


def decode_depth(b64: str, shape: tuple[int, int] | None = None) -> np.ndarray:
    data = base64.b64decode(b64)
    img = np.array(Image.open(BytesIO(data)).convert('I;16'))
    return img.astype(np.float32) / 1000.0


def encode_depth(depth_m: np.ndarray) -> str:
    depth_mm = (depth_m * 1000.0).astype(np.uint16)
    return base64.b64encode(depth_mm.tobytes()).decode("utf-8")


def decode_mask(b64: str) -> np.ndarray:
    data = base64.b64decode(b64)
    img = np.array(Image.open(BytesIO(data)).convert("L"))
    return (img > 128).astype(np.uint8)


def encode_mask(mask: np.ndarray) -> str:
    mask_img = Image.fromarray((mask.astype(np.uint8)) * 255, mode="L")
    buf = BytesIO()
    mask_img.save(buf, format="PNG")
    return base64.b64encode(buf.getvalue()).decode("utf-8")


def decode_K(arr: list[list[float]]) -> np.ndarray:
    return np.array(arr, dtype=np.float64)


def decode_pose(arr: list[list[float]]) -> np.ndarray:
    return np.array(arr, dtype=np.float64)


def encode_pose(pose: np.ndarray) -> list:
    return pose.tolist()
