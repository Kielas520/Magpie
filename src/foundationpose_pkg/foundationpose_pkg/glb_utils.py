import hashlib
import io
import json
import logging
from pathlib import Path

import cv2
import numpy as np
import trimesh

logger = logging.getLogger(__name__)

_MESHES_DIR = Path(__file__).resolve().parent.parent / "meshes"
_MESHES_DIR.mkdir(parents=True, exist_ok=True)

_CACHE_INDEX_PATH = _MESHES_DIR / "_cache_index.json"


def _load_index() -> dict:
    if _CACHE_INDEX_PATH.exists():
        try:
            return json.loads(_CACHE_INDEX_PATH.read_text())
        except (json.JSONDecodeError, OSError):
            return {}
    return {}


def _save_index(idx: dict):
    _CACHE_INDEX_PATH.write_text(json.dumps(idx, indent=2))


def make_rgba_bytes(image_bgr: np.ndarray, mask: np.ndarray) -> bytes:
    """BGR image + binary mask → RGBA PNG bytes."""
    rgba = cv2.cvtColor(image_bgr, cv2.COLOR_BGR2RGBA)
    rgba[:, :, 3] = (mask.astype(np.uint8) * 255).astype(np.uint8)
    ok, buf = cv2.imencode(".png", rgba)
    if not ok:
        raise RuntimeError("Failed to encode RGBA PNG")
    return buf.tobytes()


def _compute_key(rgba_bytes: bytes) -> str:
    return hashlib.md5(rgba_bytes).hexdigest()[:16]


def resolve_mesh(rgba_bytes: bytes, object_name: str) -> tuple[str, list, bool]:
    """Resolve mesh from dual-key cache or return placeholder for generation.

    Cache: {object_name: {"key": md5, "obj_path": "..."}, "by_key": {md5: "..."}}

    Args:
        rgba_bytes:   RGBA PNG bytes
        object_name:  VLM-assigned object name (e.g., "red_cup")

    Returns:
        (mesh_path: str, dims: [dx,dy,dz], hit: bool)
         - hit=True: cached mesh exists, mesh_path is the .obj file, dims from metadata
         - hit=False: mesh_path is the target .obj path (to save after generation), dims is empty
    """
    key = _compute_key(rgba_bytes)
    idx = _load_index()

    # 1. Name-based lookup (same object = same mesh, ignore content hash)
    entry = idx.get(object_name, {})
    obj_path = entry.get("obj_path", "")
    if obj_path:
        full = _MESHES_DIR / obj_path
        if full.exists():
            dims = entry.get("dims", [])
            if dims:
                logger.info("cache hit by name '%s' → %s", object_name, obj_path)
                return str(full), dims, True

    # 2. Content-hash lookup (different name, same rgba)
    by_key = idx.get("by_key", {})
    cached_name = by_key.get(key, "")
    if cached_name and cached_name != object_name:
        cached_entry = idx.get(cached_name, {})
        if cached_entry.get("key") == key:
            obj_path = cached_entry.get("obj_path", "")
            full = _MESHES_DIR / obj_path
            if full.exists():
                dims = cached_entry.get("dims", [])
                if dims:
                    logger.info("cache hit by content '%s' (same as '%s') → %s",
                                object_name, cached_name, obj_path)
                    return str(full), dims, True

    # 3. Miss — prepare target path
    obj_path = f"{key}.obj"
    logger.info("cache miss for '%s' key=%s → will save as %s", object_name, key, obj_path)
    return str(_MESHES_DIR / obj_path), [], False


def save_mesh_cache(rgba_bytes: bytes, object_name: str,
                    obj_path: str, dims: list):
    """Save mesh to cache index after generation."""
    key = _compute_key(rgba_bytes)
    rel = str(Path(obj_path).relative_to(_MESHES_DIR)) if obj_path.startswith(
        str(_MESHES_DIR)) else str(Path(obj_path).name)

    idx = _load_index()
    idx[object_name] = {"key": key, "obj_path": rel, "dims": dims}

    by_key = idx.get("by_key", {})
    by_key[key] = object_name
    idx["by_key"] = by_key

    _save_index(idx)
    logger.info("mesh cached: name='%s', key=%s, dims=%s", object_name, key, dims)


def glb_to_obj(glb_bytes: bytes, output_path: str) -> list:
    """GLB binary → save .obj, return dims [dx, dy, dz]."""
    mesh = trimesh.load(io.BytesIO(glb_bytes), file_type="glb")
    mesh.export(output_path)
    dims = mesh.bounding_box.extents.tolist()
    logger.info("GLB→OBJ saved: %s, dims=[%.3f, %.3f, %.3f]",
                output_path, dims[0], dims[1], dims[2])
    return dims
