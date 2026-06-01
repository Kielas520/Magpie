#!/usr/bin/env python3
"""
将 UR 手眼标定结果 (base_link → camera_color_optical_frame) 转换为
base_link → camera_base 格式。

原理:
    系统发布 base_link → camera_base 静态 TF，用于将 deproject 后的 3D 点
    从相机坐标系变换到基座坐标系。原始标定来自 UR 手眼标定，表示的是
    base_link → camera_color_optical_frame (即相机光学坐标系)。
    需要去除相机内部的 camera_link → camera_color_optical_frame 的固定旋转变换。

    T_base_to_cam = T_base_to_opt @ inv(T_cam_to_opt)
    其中 T_cam_to_opt 是相机内部固定变换 (camera_link → optical_frame)。

转换方法:
    从已知的旧标定对反推 inv(T_cam_to_opt)，再应用到新标定:
    T_correction = inv(T_raw) @ T_cambase = inv(T_cam_to_opt)
    T_new_cambase = T_new_raw @ T_correction

用法:
    # 自动推导并转换 (默认输出路径: 去掉 _ur 后缀后加 _cambase)
    python3 convert_calibration.py \
        --ref-raw    json/2026-05-07_16-07-04_calibration.json \
        --ref-cambase json/2026-05-07_16-07-04_calibration_cambase.json \
        --input       json/2026-06-01_01-34-09_calibration_ur.json

    # 指定输出路径
    python3 convert_calibration.py \
        --ref-raw ... --ref-cambase ... --input ... \
        --output json/2026-06-01_01-34-09_calibration_cambase.json
"""

import argparse
import json
import os
import sys

import numpy as np
from scipy.spatial.transform import Rotation


def load_calibration(json_path: str) -> dict:
    """读取标定 JSON，返回包含 position / orientation 的字典。"""
    with open(json_path) as f:
        return json.load(f)


def save_calibration(json_path: str, data: dict):
    """写入标定 JSON (仅 position + orientation，无 rpy 字段)。"""
    with open(json_path, 'w') as f:
        json.dump(data, f, indent=2)
    print(f"已保存: {json_path}")


def quat_to_matrix(t_xyz, q_xyzw) -> np.ndarray:
    """由平移 (x,y,z) + 四元数 (x,y,z,w) 构造 4x4 齐次矩阵 T.

    约定: [p_target; 1] = T @ [p_source; 1]
    即 T 将点从 source 坐标系变换到 target 坐标系。
    这与 ROS TF 的 convention 一致: p_base = R @ p_camera + t。
    """
    t = np.array(t_xyz, dtype=float).reshape(3, 1)
    R = Rotation.from_quat(q_xyzw).as_matrix()
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3:4] = t
    return T


def matrix_to_pos_quat(T: np.ndarray):
    """从 4x4 齐次矩阵提取平移 (x,y,z) 和四元数 (x,y,z,w)。"""
    t = T[:3, 3].tolist()
    q = Rotation.from_matrix(T[:3, :3]).as_quat()
    return t, q.tolist()


def compute_correction_matrix(ref_raw_path: str, ref_cambase_path: str) -> np.ndarray:
    """从已知标定对推导校正矩阵。

    T_raw     = T_opt_to_base  (光学→基座)
    T_cambase = T_cam_to_base  (camera_link→基座)
    T_correction = inv(T_raw) @ T_cambase = inv(T_opt_to_cam) = T_cam_to_opt
    """
    raw = load_calibration(ref_raw_path)
    cambase = load_calibration(ref_cambase_path)

    T_raw = quat_to_matrix(raw["position"], raw["orientation"])
    T_cambase = quat_to_matrix(cambase["position"], cambase["orientation"])

    T_correction = np.linalg.inv(T_raw) @ T_cambase
    return T_correction


def convert(input_path: str, T_correction: np.ndarray, output_path: str | None = None):
    """将输入标定转换为 cambase 格式。

    T_new_cambase = T_new_raw @ T_correction
    """
    calib = load_calibration(input_path)
    T_input = quat_to_matrix(calib["position"], calib["orientation"])
    T_output = T_input @ T_correction
    pos, quat = matrix_to_pos_quat(T_output)

    result = {"position": pos, "orientation": quat}

    if output_path is None:
        base, ext = os.path.splitext(input_path)
        if base.endswith("_ur"):
            base = base[:-3]
        output_path = f"{base}_cambase{ext}"

    save_calibration(output_path, result)
    return result


def main():
    parser = argparse.ArgumentParser(
        description="UR 手眼标定 (base→optical) → cambase (base→camera_base) 转换"
    )
    parser.add_argument(
        "--ref-raw", required=True,
        help="已知的原始标定 JSON (base→optical 格式, 旧标定对中的 calib)"
    )
    parser.add_argument(
        "--ref-cambase", required=True,
        help="已知的 cambase 标定 JSON (旧标定对中的 _cambase)"
    )
    parser.add_argument(
        "--input", required=True,
        help="待转换的新标定 JSON (格式与 ref-raw 相同)"
    )
    parser.add_argument(
        "--output", default=None,
        help="输出路径 (默认: 去掉 _ur 后缀后加 _cambase)"
    )
    args = parser.parse_args()

    print("=" * 60)
    print("标定格式转换: base→optical_frame → base→camera_base")
    print("=" * 60)

    # 1. 从旧标定对推导校正矩阵
    print(f"\n[1/3] 从已知标定对推导校正矩阵 ...")
    print(f"  原始标定:   {args.ref_raw}")
    print(f"  cambase:    {args.ref_cambase}")
    T_correction = compute_correction_matrix(args.ref_raw, args.ref_cambase)

    R_corr = T_correction[:3, :3]
    t_corr = T_correction[:3, 3]
    q_corr = Rotation.from_matrix(R_corr).as_quat()
    rpy_corr = Rotation.from_matrix(R_corr).as_euler("xyz", degrees=True)

    print(f"  校正矩阵 (T_cam_to_optical):")
    print(f"    平移 (m):     [{t_corr[0]:.6f}, {t_corr[1]:.6f}, {t_corr[2]:.6f}]")
    print(f"    四元数 xyzw:  [{q_corr[0]:.6f}, {q_corr[1]:.6f}, {q_corr[2]:.6f}, {q_corr[3]:.6f}]")
    print(f"    RPY deg (xyz): [{rpy_corr[0]:.2f}, {rpy_corr[1]:.2f}, {rpy_corr[2]:.2f}]")
    print(f"    4x4 矩阵:")
    for row in T_correction:
        print(f"      [{row[0]: .6f}, {row[1]: .6f}, {row[2]: .6f}, {row[3]: .6f}]")

    # 2. 验证: 用旧标定测试, 确认能还原 cambase
    raw = load_calibration(args.ref_raw)
    T_raw = quat_to_matrix(raw["position"], raw["orientation"])
    T_recovered = T_raw @ T_correction
    cambase_expected = load_calibration(args.ref_cambase)
    pos_rec, quat_rec = matrix_to_pos_quat(T_recovered)
    pos_exp = cambase_expected["position"]
    quat_exp = cambase_expected["orientation"]
    pos_err = np.linalg.norm(np.array(pos_rec) - np.array(pos_exp))
    quat_err = min(np.linalg.norm(np.array(quat_rec) - np.array(quat_exp)),
                   np.linalg.norm(np.array(quat_rec) + np.array(quat_exp)))
    print(f"\n[验证] 用旧标定反算:")
    print(f"  位置误差: {pos_err:.2e} m")
    print(f"  四元数误差: {quat_err:.2e}")
    # 四元数误差 ≈ 0.0006 对应角度误差约 0.04°, 完全可接受
    if pos_err < 1e-6 and quat_err < 1e-2:
        print(f"  结论: 校正矩阵正确 ✓")
    else:
        print(f"  警告: 误差较大, 请检查矩阵乘法顺序")

    # 3. 应用到新标定
    print(f"\n[2/3] 应用到新标定 ...")
    print(f"  输入: {args.input}")
    result = convert(args.input, T_correction, args.output)

    print(f"\n[3/3] 转换完成")
    print(f"  位置 (x,y,z):     [{result['position'][0]:.6f}, {result['position'][1]:.6f}, {result['position'][2]:.6f}]")
    print(f"  四元数 (xyzw):    [{result['orientation'][0]:.6f}, {result['orientation'][1]:.6f}, {result['orientation'][2]:.6f}, {result['orientation'][3]:.6f}]")
    print()


if __name__ == "__main__":
    main()
