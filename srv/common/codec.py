import base64
from io import BytesIO

import numpy as np
from PIL import Image


def decode_image_base64(data: str) -> np.ndarray:
    raw = base64.b64decode(data)
    img = Image.open(BytesIO(raw)).convert("RGB")
    return np.array(img)


def encode_image_base64(image: np.ndarray, format: str = "JPEG", quality: int = 95) -> str:
    img = Image.fromarray(image.astype(np.uint8))
    buf = BytesIO()
    img.save(buf, format=format, quality=quality)
    return base64.b64encode(buf.getvalue()).decode("utf-8")


def encode_mask_png_base64(mask: np.ndarray) -> str:
    mask_img = Image.fromarray(mask.astype(np.uint8) * 255, mode="L")
    buf = BytesIO()
    mask_img.save(buf, format="PNG")
    return base64.b64encode(buf.getvalue()).decode("utf-8")


def decode_mask_png_base64(data: str) -> np.ndarray:
    raw = base64.b64decode(data)
    img = Image.open(BytesIO(raw)).convert("L")
    return (np.array(img) > 128)
