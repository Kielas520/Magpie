#!/usr/bin/env python3
from pathlib import Path
import trimesh

CONFIG = {
    "mesh": "src/foundationpose_pkg/meshes/79f8ecf28c007c29.obj",
    "wireframe": False,
    "opacity": 1.0,
}

def main():
    mesh_path = Path(CONFIG["mesh"]).expanduser().resolve()
    if not mesh_path.exists():
        print(f"mesh not found: {mesh_path}")
        return

    scene = trimesh.load(str(mesh_path))

    if isinstance(scene, trimesh.Scene):
        geometries = list(scene.geometry.values())
        if not geometries:
            print("empty scene")
            return
        mesh = geometries[0]
    else:
        mesh = scene

    has_color = (
        hasattr(mesh.visual, "material")
        or (hasattr(mesh.visual, "face_colors") and mesh.visual.face_colors is not None and len(mesh.visual.face_colors) > 0)
    )
    if not has_color:
        mesh.visual.face_colors = [200, 200, 200, 255]

    meshes = [mesh]
    if CONFIG.get("wireframe"):
        wire = trimesh.Trimesh(vertices=mesh.vertices.copy(), faces=mesh.faces.copy())
        wire.visual.face_colors = [200, 200, 200, 80]
        meshes.append(wire)
        meshes.append(trimesh.creation.axis(origin_size=0.02, axis_radius=0.005, axis_length=0.1))

    print(f"loaded: {mesh_path}")
    print(f"  vertices: {len(mesh.vertices)}")
    print(f"  faces: {len(mesh.faces)}")
    if hasattr(mesh, "bounding_box") and mesh.bounding_box is not None:
        extents = mesh.bounding_box.extents
        print(f"  bbox size: [{extents[0]:.3f}, {extents[1]:.3f}, {extents[2]:.3f}]")

    print("opening viewer (close window to exit)...")
    scene_to_show = trimesh.Scene(meshes) if len(meshes) > 1 else mesh
    scene_to_show.show()

if __name__ == "__main__":
    main()
