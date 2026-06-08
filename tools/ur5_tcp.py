#!/usr/bin/env python3
"""UR5 TCP 位姿读取 + 工作空间角点示教（独立启动，直连 RTDE）。

用法:
  python3 tools/ur5_tcp.py                             # 查看当前 TCP 位姿
  python3 tools/ur5_tcp.py --teach-corners             # 示教工作空间 8 角点
  python3 tools/ur5_tcp.py --robot-ip 192.168.10.174   # 指定 IP
"""

import argparse
import math
import os
import sys
import time

ROBOT_IP_DEFAULT = "192.168.10.174"

CORNER_NAMES = [
    "底面-角1 (近base_link)", "底面-角2 (逆时针)", "底面-角3 (逆时针)", "底面-角4",
    "顶面-角1 (近base_link)", "顶面-角2 (逆时针)", "顶面-角3 (逆时针)", "顶面-角4",
]


def _get_robot_ip() -> str:
    parser = argparse.ArgumentParser(add_help=False)
    parser.add_argument('--robot-ip', default=ROBOT_IP_DEFAULT)
    args, _ = parser.parse_known_args()
    return args.robot_ip


def _connect_rtde(robot_ip: str):
    try:
        import rtde_receive
    except ImportError:
        print("\u274c ur-rtde not installed. pip install ur-rtde")
        sys.exit(1)

    print(f"\U0001f50c 连接 UR5 @ {robot_ip} ...")
    try:
        recv = rtde_receive.RTDEReceiveInterface(robot_ip)
    except Exception as e:
        print(f"\u274c 连接失败: {e}")
        sys.exit(1)
    return recv


def _tcp_to_pose(tcp: list[float]) -> dict:
    """RTDE TCP [x,y,z,rx,ry,rz] 轴角 → 位姿 dict."""
    x, y, z = float(tcp[0]), float(tcp[1]), float(tcp[2])
    rx, ry, rz = float(tcp[3]), float(tcp[4]), float(tcp[5])

    angle = math.sqrt(rx * rx + ry * ry + rz * rz)
    if angle > 1e-10:
        ax, ay, az = rx / angle, ry / angle, rz / angle
        half = angle / 2.0
        qx = ax * math.sin(half)
        qy = ay * math.sin(half)
        qz = az * math.sin(half)
        qw = math.cos(half)
    else:
        qx, qy, qz, qw = 0.0, 0.0, 0.0, 1.0

    roll = math.degrees(math.atan2(2.0 * (qw * rx + ry * rz),
                                    1.0 - 2.0 * (rx * rx + ry * ry)))
    pitch = math.degrees(math.asin(max(-1.0, min(1.0, 2.0 * (qw * ry - rz * rx)))))
    yaw = math.degrees(math.atan2(2.0 * (qw * rz + rx * ry),
                                   1.0 - 2.0 * (ry * ry + rz * rz)))

    return dict(x=x, y=y, z=z,
                qx=qx, qy=qy, qz=qz, qw=qw,
                roll=roll, pitch=pitch, yaw=yaw)


def print_status(recv):
    tcp = recv.getActualTCPPose()
    if tcp is None or len(tcp) < 6:
        print("[TCP] 无法读取 TCP 位姿")
    else:
        p = _tcp_to_pose(tcp)
        print(f"[TCP] right_arm_flange_link (base_link):")
        print(f"  x={p['x']:.4f}  y={p['y']:.4f}  z={p['z']:.4f}")
        print(f"  q=({p['qx']:.4f}, {p['qy']:.4f}, {p['qz']:.4f}, {p['qw']:.4f})")
        print(f"  RPY=({p['roll']:.1f}, {p['pitch']:.1f}, {p['yaw']:.1f}) deg")

    q = recv.getActualQ()
    if q is not None and len(q) >= 6:
        q_deg = [math.degrees(v) for v in q[:6]]
        joint_names = [
            "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
            "wrist_1_joint", "wrist_2_joint", "wrist_3_joint",
        ]
        print("[JNT] 关节角 (deg):")
        for name, deg in zip(joint_names, q_deg):
            print(f"  {name:<30s} {deg:8.3f}")
    else:
        print("[JNT] 无 /joint_states")


def _read_yaml_lines(yaml_path: str) -> list[str]:
    try:
        with open(yaml_path, 'r') as f:
            return f.readlines()
    except FileNotFoundError:
        return []


def _write_yaml_lines(yaml_path: str, lines: list[str]):
    with open(yaml_path, 'w') as f:
        f.writelines(lines)


def _update_yaml_param(yaml_path: str, param_name: str, yaml_line: str):
    lines = _read_yaml_lines(yaml_path)
    if not lines:
        print(f"\u26a0\ufe0f 找不到 {yaml_path}")
        print(f"   请手动: {yaml_line}")
        return

    updated = False
    for i, line in enumerate(lines):
        if line.strip().startswith(param_name + ':'):
            lines[i] = yaml_line + '\n'
            updated = True
            break

    if updated:
        _write_yaml_lines(yaml_path, lines)
        print(f"\u2705 已写入 {yaml_path}")
    else:
        print(f"\u26a0\ufe0f 未找到参数 '{param_name}'，请手动添加:")


def teach_corners(recv):
    print("\n" + "=" * 60)
    print("  工作空间 8 角点示教")
    print("  底面4点 → 顶面4点，逆时针，每面第1点靠近 base_link")
    print("  按 Ctrl+C 随时退出")
    print("=" * 60)

    corners = []

    for i in range(8):
        print(f"\n  ▶ 角点 {i+1}/8: {CORNER_NAMES[i]}")
        print("    将 UR5 末端移到该角点，按 Enter 记录...")
        try:
            input()
        except (EOFError, KeyboardInterrupt):
            print("\n\n  示教中断")
            break

        tcp = recv.getActualTCPPose()
        if tcp is None or len(tcp) < 6:
            print("    [FAIL] 读取 TCP 失败，跳过")
            corners.extend([0.0, 0.0, 0.0])
            continue

        x = round(float(tcp[0]), 4)
        y = round(float(tcp[1]), 4)
        z = round(float(tcp[2]), 4)
        print(f"    \u2713 记录: [{x}, {y}, {z}]")
        corners.extend([x, y, z])

    if len(corners) < 24:
        while len(corners) < 24:
            corners.append(0.0)

    flat_str = ', '.join(f'{v:.4f}' for v in corners)
    yaml_line = f'    workspace_corners: [{flat_str}]'

    repo_root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    exec_yaml = os.path.join(
        repo_root, 'src', 'global_executer_pkg', 'config', 'global_executer.yaml')

    print(f"\n  写入: {yaml_line}")
    _update_yaml_param(exec_yaml, 'workspace_corners', yaml_line)
    print("\n工作空间 8 角点示教完成")


def main():
    parser = argparse.ArgumentParser(description='UR5 TCP 位姿读取（直连 RTDE，独立启动）')
    parser.add_argument('--teach-corners', action='store_true',
                        help='交互式示教工作空间 8 角点')
    parser.add_argument('--robot-ip', default=ROBOT_IP_DEFAULT,
                        help=f'UR5 控制柜 IP (默认: {ROBOT_IP_DEFAULT})')
    args = parser.parse_args()

    recv = _connect_rtde(args.robot_ip)

    try:
        if args.teach_corners:
            teach_corners(recv)
        else:
            print("\n当前 UR5 状态:")
            print_status(recv)
    except KeyboardInterrupt:
        print("\n中断")
    finally:
        recv.disconnect()


if __name__ == '__main__':
    main()
