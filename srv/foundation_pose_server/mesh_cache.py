import base64
import logging
import os
from pathlib import Path

import numpy as np
import trimesh

logger = logging.getLogger(__name__)


def _extract_trimesh(loaded):
    if isinstance(loaded, trimesh.Scene):
        meshes = []
        for g in loaded.geometry.values():
            if isinstance(g, trimesh.Trimesh):
                meshes.append(g)
            elif hasattr(g, "geometry") and isinstance(g, dict):
                for v in g.values():
                    if isinstance(v, trimesh.Trimesh):
                        meshes.append(v)
        if not meshes:
            raise RuntimeError("GLB contains no Trimesh geometries")
        if len(meshes) == 1:
            return meshes[0]
        return trimesh.util.concatenate(meshes)
    if isinstance(loaded, trimesh.Trimesh):
        return loaded
    raise RuntimeError(f"Unsupported mesh type: {type(loaded)}")


class MeshCache:
    def __init__(self, mesh_root: str, max_size: int = 10):
        self.mesh_root = Path(mesh_root)
        self.max_size = max_size
        self._cache: dict[str, dict] = {}
        self._access_order: list[str] = []

    def _resolve_path(self, mesh_path: str) -> str:
        if os.path.isabs(mesh_path):
            return mesh_path
        return str(self.mesh_root / mesh_path)

    def _save_inline_mesh(self, mesh_path: str, mesh_data: str) -> str:
        filename = Path(mesh_path).name
        save_path = str(self.mesh_root / filename)
        self.mesh_root.mkdir(parents=True, exist_ok=True)
        with open(save_path, "wb") as f:
            f.write(base64.b64decode(mesh_data))
        logger.info("saved inline mesh: %s", save_path)
        return filename

    def load(self, mesh_path: str, mesh_data: str = None) -> dict:
        if mesh_data is not None:
            mesh_path = self._save_inline_mesh(mesh_path, mesh_data)

        resolved = self._resolve_path(mesh_path)
        if mesh_path in self._cache:
            self._touch(mesh_path)
            return self._cache[mesh_path]

        logger.info("loading mesh: %s", resolved)
        if not os.path.isfile(resolved):
            raise FileNotFoundError(f"mesh not found: {resolved}")

        loaded = trimesh.load(resolved)
        mesh = _extract_trimesh(loaded)

        # ── 显存优化: 简化 mesh ──
        target_faces = 4000
        if len(mesh.faces) > target_faces:
            logger.info("simplifying mesh faces %d → %d", len(mesh.faces), target_faces)
            mesh = mesh.simplify_quadric_decimation(face_count=target_faces)

        # ── 显存优化: 压缩纹理 ──
        max_tex = 256
        if hasattr(mesh.visual, 'material') and mesh.visual.material is not None:
            mat = mesh.visual.material
            if hasattr(mat, 'image') and mat.image is not None:
                img = mat.image
                w, h = img.size
                if max(w, h) > max_tex:
                    new_size = tuple(int(s * max_tex / max(w, h)) for s in (w, h))
                    mat.image = img.resize(new_size)
                    logger.info("resized mesh texture %dx%d → %dx%d", w, h, *new_size)
            if hasattr(mat, 'baseColorTexture') and mat.baseColorTexture is not None:
                tex = mat.baseColorTexture
                if hasattr(tex, 'size'):
                    w, h = tex.size
                    if max(w, h) > max_tex:
                        new_size = tuple(int(s * max_tex / max(w, h)) for s in (w, h))
                        mat.baseColorTexture = tex.resize(new_size)
                        logger.info("resized baseColorTexture %dx%d → %dx%d", w, h, *new_size)

        model_pts = np.array(mesh.vertices, dtype=np.float64)
        model_normals = np.array(mesh.vertex_normals, dtype=np.float64)
        symmetry_tfs = _detect_symmetry(resolved)

        bbox = mesh.bounding_box.extents
        entry = {
            "model_pts": model_pts,
            "model_normals": model_normals,
            "mesh": mesh,
            "symmetry_tfs": symmetry_tfs,
            "bbox": bbox.tolist(),
        }

        self._evict_if_needed()
        self._cache[mesh_path] = entry
        self._access_order.append(mesh_path)
        return entry

    def _touch(self, mesh_path: str):
        if mesh_path in self._access_order:
            self._access_order.remove(mesh_path)
        self._access_order.append(mesh_path)

    def _evict_if_needed(self):
        while len(self._cache) >= self.max_size:
            old = self._access_order.pop(0)
            logger.debug("evicting mesh from cache: %s", old)
            del self._cache[old]


def _detect_symmetry(mesh_path: str) -> np.ndarray | None:
    symmetry_path = os.path.splitext(mesh_path)[0] + "_symmetry.npy"
    if os.path.isfile(symmetry_path):
        return np.load(symmetry_path)
    return None
