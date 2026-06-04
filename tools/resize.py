import numpy as np


def parse_obj(obj_path):
    vertices = []
    colors = []
    faces = []

    with open(obj_path, "r", encoding="utf-8") as f:
        for line in f:
            line = line.strip()
            if not line:
                continue

            parts = line.split()

            # 顶点: v x y z 或 v x y z r g b
            if parts[0] == "v":
                if len(parts) < 4:
                    continue

                x, y, z = map(float, parts[1:4])
                vertices.append([x, y, z])

                if len(parts) >= 7:
                    r, g, b = map(float, parts[4:7])
                    colors.append([r, g, b])
                else:
                    colors.append(None)

            # 面: f v1 v2 v3 或 f v1/... v2/... v3/...
            elif parts[0] == "f":
                face = []
                for p in parts[1:]:
                    vid = int(p.split("/")[0]) - 1
                    face.append(vid)
                faces.append(face)

    vertices = np.asarray(vertices, dtype=np.float64)
    return vertices, colors, faces


def save_obj(obj_path, vertices, colors, faces):
    with open(obj_path, "w", encoding="utf-8") as f:
        for v, c in zip(vertices, colors):
            if c is not None:
                f.write(
                    f"v {v[0]:.6f} {v[1]:.6f} {v[2]:.6f} "
                    f"{c[0]:.6f} {c[1]:.6f} {c[2]:.6f}\n"
                )
            else:
                f.write(f"v {v[0]:.6f} {v[1]:.6f} {v[2]:.6f}\n")

        for face in faces:
            face_str = " ".join(str(idx + 1) for idx in face)
            f.write(f"f {face_str}\n")


def compute_extents(vertices):
    """
    返回模型在 x/y/z 三个方向上的尺寸
    """
    vmin = vertices.min(axis=0)
    vmax = vertices.max(axis=0)
    extents = vmax - vmin
    return extents  # [dx, dy, dz]


def scale_obj_by_longest_side(input_obj, output_obj, real_size):
    """
    按最长边等比例缩放
    real_size: 目标最长边长度，例如 0.048（单位由你自己决定，通常是米）
    """
    vertices, colors, faces = parse_obj(input_obj)

    if vertices.shape[0] == 0:
        raise ValueError("没有读取到任何顶点，请检查 OBJ 文件。")

    extents = compute_extents(vertices)
    longest_side = float(np.max(extents))

    if longest_side <= 0:
        raise ValueError("模型最长边尺寸无效，无法缩放。")

    scale = real_size / longest_side
    vertices_scaled = vertices * scale

    save_obj(output_obj, vertices_scaled, colors, faces)

    axis_names = ["x", "y", "z"]
    longest_axis = axis_names[int(np.argmax(extents))]

    print("原始尺寸:")
    print(f"  x: {extents[0]:.6f}")
    print(f"  y: {extents[1]:.6f}")
    print(f"  z: {extents[2]:.6f}")
    print(f"最长边方向: {longest_axis}")
    print(f"原始最长边: {longest_side:.6f}")
    print(f"目标最长边: {real_size:.6f}")
    print(f"缩放比例: {scale:.6f}")
    print(f"新模型已保存到: {output_obj}")


if __name__ == "__main__":
    input_obj = "mesh_vertex_colors1.obj"   # 改成你的输入模型路径
    output_obj = "scaled_mesh1.obj"         # 改成你的输出模型路径
    real_size = 0.05                      # 目标最长边长度

    scale_obj_by_longest_side(input_obj, output_obj, real_size)