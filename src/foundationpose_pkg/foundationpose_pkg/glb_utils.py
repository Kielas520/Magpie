import hashlib
import io
import json
import logging
import tempfile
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


def _extract_mesh(loaded) -> trimesh.Trimesh:
    if isinstance(loaded, trimesh.Scene):
        meshes = []
        for g in loaded.geometry.values():
            if isinstance(g, trimesh.Trimesh):
                meshes.append(g)
            elif hasattr(g, 'geometry') and isinstance(g, dict):
                for v in g.values():
                    if isinstance(v, trimesh.Trimesh):
                        meshes.append(v)
        if not meshes:
            raise RuntimeError("GLB contains no Trimesh geometries")
        if len(meshes) == 1:
            return meshes[0]
        combined = trimesh.util.concatenate(meshes)
        return combined
    if isinstance(loaded, trimesh.Trimesh):
        return loaded
    raise RuntimeError(f"Unsupported mesh type: {type(loaded)}")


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

    Cache: {object_name: {"key": md5, "mesh_path": "..."}, "by_key": {md5: "..."}}
    Uses .glb format (self-contained with texture).

    Returns:
        (mesh_path: str, dims: [dx,dy,dz], hit: bool)
         - hit=True: cached mesh exists, mesh_path is the .glb file, dims from metadata
         - hit=False: mesh_path is the target .glb path (to save after generation), dims is empty
    """
    key = _compute_key(rgba_bytes)
    idx = _load_index()

    entry = idx.get(object_name, {})
    mesh_path = entry.get("mesh_path", "")
    if mesh_path:
        full = _MESHES_DIR / mesh_path
        if full.exists():
            dims = entry.get("dims", [])
            if dims:
                logger.info("cache hit by name '%s' → %s", object_name, mesh_path)
                return str(full), dims, True

    by_key = idx.get("by_key", {})
    cached_name = by_key.get(key, "")
    if cached_name and cached_name != object_name:
        cached_entry = idx.get(cached_name, {})
        if cached_entry.get("key") == key:
            mesh_path = cached_entry.get("mesh_path", "")
            full = _MESHES_DIR / mesh_path
            if full.exists():
                dims = cached_entry.get("dims", [])
                if dims:
                    logger.info("cache hit by content '%s' (same as '%s') → %s",
                                object_name, cached_name, mesh_path)
                    return str(full), dims, True

    mesh_path = f"{key}.glb"
    logger.info("cache miss for '%s' key=%s → will save as %s", object_name, key, mesh_path)
    return str(_MESHES_DIR / mesh_path), [], False


def save_mesh_cache(rgba_bytes: bytes, object_name: str,
                    mesh_path: str, dims: list):
    """Save mesh to cache index after generation."""
    key = _compute_key(rgba_bytes)
    rel = str(Path(mesh_path).relative_to(_MESHES_DIR)) if mesh_path.startswith(
        str(_MESHES_DIR)) else str(Path(mesh_path).name)

    idx = _load_index()
    idx[object_name] = {"key": key, "mesh_path": rel, "dims": dims}

    by_key = idx.get("by_key", {})
    by_key[key] = object_name
    idx["by_key"] = by_key

    _save_index(idx)
    logger.info("mesh cached: name='%s', key=%s, dims=%s", object_name, key, dims)


def glb_to_obj(glb_bytes: bytes, output_path: str) -> list:
    """Save Hunyuan3D GLB binary to .glb, return dims [dx, dy, dz].

    The file is saved as .glb to preserve texture data (OBJ loses texture
    when transferred without MTL+PNG companion files).
    """
    if not output_path.endswith(".glb"):
        output_path = output_path.replace(".obj", ".glb")

    mesh = _extract_mesh(trimesh.load(io.BytesIO(glb_bytes), file_type="glb"))
    mesh.export(output_path)
    dims = mesh.bounding_box.extents.tolist()
    logger.info("GLB saved: %s, dims=[%.3f, %.3f, %.3f]",
                output_path, dims[0], dims[1], dims[2])
    return dims


def estimate_real_size(mask: np.ndarray, depth_mm: np.ndarray,
                       K: np.ndarray) -> float:
    """Estimate real-world object extent from mask + depth + intrinsics.

    Uses mask pixel span and median depth to compute approximate physical size.
    Returns the longest dimension in meters.
    """
    rows, cols = np.where(mask > 0)
    if len(rows) < 4:
        return 0.1
    h_px = float(rows.ptp())
    w_px = float(cols.ptp())
    z_vals = depth_mm[mask > 0]
    z_vals = z_vals[z_vals > 0]
    if len(z_vals) == 0:
        return 0.1
    z_m = np.median(z_vals) / 1000.0
    if z_m <= 0.001:
        return 0.1
    fx = K[0, 0]
    fy = K[1, 1]
    real_h = h_px * z_m / fy
    real_w = w_px * z_m / fx
    raw_size = float(max(real_w, real_h))
    return max(raw_size, 0.02)


def scale_mesh(mesh_path: str, target_size_m: float) -> tuple[str, list]:
    """Scale mesh so its longest dimension equals target_size_m.

    Returns (mesh_path, dims) where dims is [dx, dy, dz].
    The original file is NEVER modified. If scaling is needed the scaled
    mesh is saved to a temp file — the caller should unlink it after use.

    Handles both .glb (self-contained with texture) and legacy .obj files.
    """
    loaded = trimesh.load(mesh_path)
    mesh = _extract_mesh(loaded)

    extents = mesh.bounding_box.extents
    max_dim = float(max(extents))
    if max_dim <= 0 or target_size_m <= 0:
        return mesh_path, extents.tolist()
    scale = target_size_m / max_dim
    if 0.9 < scale < 1.1:
        return mesh_path, extents.tolist()

    mesh.apply_scale(scale)
    new_dims = mesh.bounding_box.extents.tolist()

    # Save to a temp file — never touch the original
    tmp = tempfile.NamedTemporaryFile(suffix=".glb", delete=False)
    try:
        mesh.export(tmp.name)
    except Exception:
        Path(tmp.name).unlink(missing_ok=True)
        raise
    logger.info("mesh scaled %.3fx (%.3fm → %.3fm) dims=%s → %s tmp=%s",
                scale, max_dim, target_size_m, extents.tolist(), new_dims, tmp.name)
    return tmp.name, new_dims
