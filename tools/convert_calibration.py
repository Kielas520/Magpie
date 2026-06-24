#!/usr/bin/env python3
"""
将 UR 手眼标定结果 (base_link → camera_color_optical_frame) 转换为
base_link → camera_base 格式。

原理:
    T_base_to_camera = T_base_to_optical @ inv(T_camera_to_optical)
    T_camera_to_optical 是相机内部固定变换 (camera_link → optical_frame)。

    T_correction = inv(T_raw) @ T_cambase = inv(T_camera_to_optical)
    对新的 raw 标定: T_new_cambase = T_new_raw @ T_correction

首次运行从 ref_raw/ref_cambase 推导校正矩阵并缓存。
之后直接把需要转换的路径填到 CFG["input"] 里跑就行。
想重新推导时把 CFG["rebuild"] 设为 True。

用法:
    python3 tools/convert_calibration.py
"""

import json
import os

import numpy as np
from scipy.spatial.transform import Rotation

# ============================================================
#  配置 — 改这里就好
# ============================================================
CFG = {
    # 待转换的标定文件
    "input":       "/home/tsingtech/Magpie/src/object_pose_pkg/json/2026-06-09_22-18-43_calibration.json",
    # 行为配置
    "use_standard": True,      # True=使用REP103固定旋转, False=从参考标定推导
    "rebuild":     False,      # use_standard=False 时, True=重新计算校正矩阵
    "output":      None,
    # 以下仅在 use_standard=False 时使用
    "ref_raw":     "/home/tsingtech/Magpie/src/object_pose_pkg/json/2026-05-07_16-07-04_calibration.json",
    "ref_cambase": "/home/tsingtech/Magpie/src/object_pose_pkg/json/2026-05-07_16-07-04_calibration_cambase.json",
    "cache":       "tools/json/_correction_matrix.json",
}

# ============================================================
#  工具函数
# ============================================================

def load_json(path: str) -> dict:
    with open(path) as f:
        return json.load(f)


def save_json(path: str, data: dict):
    os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
    with open(path, "w") as f:
        json.dump(data, f, indent=2)
        f.write("\n")
    print(f"已保存: {path}", flush=True)


def quat_to_matrix(t_xyz, q_xyzw) -> np.ndarray:
    t = np.array(t_xyz, dtype=float).reshape(3, 1)
    R = Rotation.from_quat(q_xyzw).as_matrix()
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3:4] = t
    return T


def matrix_to_pos_quat(T: np.ndarray):
    t = T[:3, 3].tolist()
    q = Rotation.from_matrix(T[:3, :3]).as_quat().tolist()
    return t, q


def print_matrix(label: str, T: np.ndarray, deg: bool = True):
    R = T[:3, :3]
    t = T[:3, 3]
    q = Rotation.from_matrix(R).as_quat()
    rpy = Rotation.from_matrix(R).as_euler("xyz", degrees=True)
    print(f"  {label}:")
    print(f"    平移 (m):     [{t[0]:.6f}, {t[1]:.6f}, {t[2]:.6f}]")
    print(f"    四元数 xyzw:  [{q[0]:.6f}, {q[1]:.6f}, {q[2]:.6f}, {q[3]:.6f}]")
    print(f"    RPY deg (xyz): [{rpy[0]:.2f}, {rpy[1]:.2f}, {rpy[2]:.2f}]")


def get_standard_correction() -> np.ndarray:
    """REP 103 固定旋转: camera_color_optical_frame → camera_base.
    
    光学帧 (X右 Y下 Z前) → 机身帧 (X前 Y左 Z上)
    与 Kinect 驱动发布的 camera_base → rgb_camera_link 配套使用。
    """
    R_opt_to_cam = np.array([
        [ 0, -1,  0],
        [ 0,  0, -1],
        [ 1,  0,  0],
    ], dtype=float)
    T = np.eye(4)
    T[:3, :3] = R_opt_to_cam
    return T


def compute_correction(ref_raw: str, ref_cambase: str) -> np.ndarray:
    raw = load_json(ref_raw)
    cambase = load_json(ref_cambase)
    T_raw = quat_to_matrix(raw["position"], raw["orientation"])
    T_cambase = quat_to_matrix(cambase["position"], cambase["orientation"])
    return np.linalg.inv(T_raw) @ T_cambase


def load_correction() -> np.ndarray | None:
    if not os.path.exists(CFG["cache"]):
        return None
    data = load_json(CFG["cache"])
    return np.array(data["matrix"])


def save_correction(T: np.ndarray):
    save_json(CFG["cache"], {"matrix": T.tolist()})
    print("校正矩阵已缓存:", CFG["cache"], flush=True)


def verify_correction(T_correction: np.ndarray, ref_raw: str, ref_cambase: str):
    raw = load_json(ref_raw)
    T_raw = quat_to_matrix(raw["position"], raw["orientation"])
    T_recovered = T_raw @ T_correction
    cambase = load_json(ref_cambase)
    pos_rec, quat_rec = matrix_to_pos_quat(T_recovered)
    pos_exp = cambase["position"]
    quat_exp = cambase["orientation"]
    pos_err = np.linalg.norm(np.array(pos_rec) - np.array(pos_exp))
    quat_err = min(np.linalg.norm(np.array(quat_rec) - np.array(quat_exp)),
                   np.linalg.norm(np.array(quat_rec) + np.array(quat_exp)))
    print(f"\n[验证]")
    print(f"  位置误差:   {pos_err:.2e} m")
    print(f"  四元数误差: {quat_err:.2e}")
    if pos_err < 1e-6 and quat_err < 1e-2:
        print(f"  结论: 校正矩阵正确 ✓")
    else:
        print(f"  警告: 误差较大, 请检查矩阵乘法顺序")
    return pos_err < 1e-6 and quat_err < 1e-2


def convert(input_path: str, T_correction: np.ndarray, output_path: str | None = None):
    calib = load_json(input_path)
    T_input = quat_to_matrix(calib["position"], calib["orientation"])
    T_output = T_input @ T_correction
    pos, quat = matrix_to_pos_quat(T_output)

    result = {"position": pos, "orientation": quat}

    if output_path is None:
        base, ext = os.path.splitext(input_path)
        if base.endswith("_ur"):
            base = base[:-3]
        output_path = f"{base}_cambase{ext}"

    save_json(output_path, result)
    return result


# ============================================================
#  主流程
# ============================================================

def main():
    print("=" * 60)
    print("标定格式转换: base→optical_frame → base→camera_base")
    print("=" * 60)

    use_standard = CFG.get("use_standard", True)

    if use_standard:
        # 使用 REP 103 固定旋转 (推荐)
        print("\n[模式] 标准 REP 103 光学帧旋转 (不依赖历史标定)")
        T_correction = get_standard_correction()
        print_matrix("T_correction (optical→camera_base, REP103)", T_correction)
    else:
        # 旧模式: 从参考标定对推导
        rebuild = CFG["rebuild"]
        T_correction = load_correction()
        if T_correction is None:
            print("\n[缓存未命中] 从参考标定对推导 ...")
            rebuild = True
        elif rebuild:
            print("\n[缓存配置 rebuild=True] 强制重新推导校正矩阵 ...")
        else:
            print(f"\n[✓] 使用缓存: {CFG['cache']}")

        if rebuild:
            print(f"  ref_raw:     {CFG['ref_raw']}")
            print(f"  ref_cambase: {CFG['ref_cambase']}")
            T_correction = compute_correction(CFG["ref_raw"], CFG["ref_cambase"])
            print_matrix("T_correction (camera→optical)", T_correction)
            if verify_correction(T_correction, CFG["ref_raw"], CFG["ref_cambase"]):
                save_correction(T_correction)

    # 2. 转换
    print(f"\n[转换]")
    print(f"  输入: {CFG['input']}")
    result = convert(CFG["input"], T_correction, CFG["output"])
    print_matrix("输出 (base→camera_base)", quat_to_matrix(result["position"], result["orientation"]))
    print(f"\n[完成]")


if __name__ == "__main__":
    main()
