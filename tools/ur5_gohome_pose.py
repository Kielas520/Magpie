#!/usr/bin/env python3
"""
示教 home 位姿 — 读取 UR5 当前关节角 + TCP 位姿，写入对应 YAML。

写入目标:
  1. 关节角 → ur_rtde_controller.yaml (home_joint_positions)
  2. TCP Pose → global_executer.yaml (ur5_gohome_pose)

用法:
  python3 tools/ur5_gohome_pose.py [robot_ip]

默认 ip=192.168.10.174
"""

import math
import sys
import os

ROBOT_IP = sys.argv[1] if len(sys.argv) > 1 else "192.168.10.174"

try:
    import rtde_receive
except ImportError:
    print("\u274c ur-rtde not installed.\n" "请先安装: pip install ur-rtde")
    sys.exit(1)

print(f"\U0001f50c 连接 UR5 @ {ROBOT_IP} ...")
try:
    recv = rtde_receive.RTDEReceiveInterface(ROBOT_IP)
except Exception as e:
    print(f"\u274c 连接失败: {e}")
    sys.exit(1)

# ── 读取关节角 ──
q = recv.getActualQ()
if q is None or len(q) < 6:
    print("\u274c 无法读取关节角")
    sys.exit(1)

q_deg = [math.degrees(v) for v in q[:6]]
q_rad = [float(v) for v in q[:6]]

print()
print("\U0001f4d0 当前关节角:")
print(f"    shoulder_pan:  {q_deg[0]:8.2f}\u00b0   ({q_rad[0]:.4f} rad)")
print(f"    shoulder_lift: {q_deg[1]:8.2f}\u00b0   ({q_rad[1]:.4f} rad)")
print(f"    elbow:         {q_deg[2]:8.2f}\u00b0   ({q_rad[2]:.4f} rad)")
print(f"    wrist_1:       {q_deg[3]:8.2f}\u00b0   ({q_rad[3]:.4f} rad)")
print(f"    wrist_2:       {q_deg[4]:8.2f}\u00b0   ({q_rad[4]:.4f} rad)")
print(f"    wrist_3:       {q_deg[5]:8.2f}\u00b0   ({q_rad[5]:.4f} rad)")
print()

# ── 读取 TCP 位姿 ──
tcp = recv.getActualTCPPose()
if tcp is None or len(tcp) < 6:
    print("\u26a0\ufe0f 无法读取 TCP 位姿, 跳过 Cartesian pose")
    tcp = None
else:
    print("\U0001f4d0 当前 TCP 位姿 (base_link):")
    print(f"    x={tcp[0]:.4f}  y={tcp[1]:.4f}  z={tcp[2]:.4f}")
    print(f"    rx={tcp[3]:.4f}  ry={tcp[4]:.4f}  rz={tcp[5]:.4f}  (轴角)")
    print()

# ── 写入 ur_rtde_controller.yaml (关节角) ──
repo_root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
rtde_yaml_path = os.path.join(
    repo_root, "src", "ur_rtde_control_pkg", "config", "ur_rtde_controller.yaml"
)

joint_yaml_line = (
    f"    home_joint_positions: [{q_rad[0]:.4f}, {q_rad[1]:.4f}, "
    f"{q_rad[2]:.4f}, {q_rad[3]:.4f}, {q_rad[4]:.4f}, {q_rad[5]:.4f}]"
)

try:
    with open(rtde_yaml_path, "r") as f:
        lines = f.readlines()

    updated = False
    for i, line in enumerate(lines):
        if line.strip().startswith("home_joint_positions:"):
            lines[i] = joint_yaml_line + "\n"
            updated = True
            break

    if updated:
        with open(rtde_yaml_path, "w") as f:
            f.writelines(lines)
        print(f"\u2705 关节角已写入 {rtde_yaml_path}")
        print(f"   {joint_yaml_line}")
    else:
        print("\u26a0\ufe0f 请手动将以下行加入 ur_rtde_controller.yaml:")
        print(f"   {joint_yaml_line}")
except FileNotFoundError:
    print(f"\u26a0\ufe0f 找不到 {rtde_yaml_path}")
    print(f"   请手动将以下行加入 ur_rtde_controller.yaml:")
    print(f"   {joint_yaml_line}")

# ── 写入 global_executer.yaml (TCP Pose) ──
if tcp is not None:
    # 轴角 → 四元数
    rx, ry, rz = tcp[3], tcp[4], tcp[5]
    angle = math.sqrt(rx * rx + ry * ry + rz * rz)
    if angle > 1e-10:
        ax, ay, az = rx / angle, ry / angle, rz / angle
        qx = ax * math.sin(angle / 2.0)
        qy = ay * math.sin(angle / 2.0)
        qz = az * math.sin(angle / 2.0)
        qw = math.cos(angle / 2.0)
    else:
        qx, qy, qz, qw = 0.0, 0.0, 0.0, 1.0

    tcp_yaml_line = (
        f"    ur5_gohome_pose: [{tcp[0]:.4f}, {tcp[1]:.4f}, {tcp[2]:.4f}, "
        f"{qx:.4f}, {qy:.4f}, {qz:.4f}, {qw:.4f}]"
    )

    exec_yaml_path = os.path.join(
        repo_root, "src", "global_executer_pkg", "config", "global_executer.yaml"
    )

    try:
        with open(exec_yaml_path, "r") as f:
            lines = f.readlines()

        updated = False
        for i, line in enumerate(lines):
            if line.strip().startswith("ur5_gohome_pose:"):
                lines[i] = tcp_yaml_line + "\n"
                updated = True
                break

        if updated:
            with open(exec_yaml_path, "w") as f:
                f.writelines(lines)
            print(f"\u2705 TCP 位姿已写入 {exec_yaml_path}")
            print(f"   {tcp_yaml_line}")
        else:
            print("\u26a0\ufe0f 请手动将以下行加入 global_executer.yaml:")
            print(f"   {tcp_yaml_line}")
    except FileNotFoundError:
        print(f"\u26a0\ufe0f 找不到 {exec_yaml_path}")
        print(f"   请手动将以下行加入 global_executer.yaml:")
        print(f"   {tcp_yaml_line}")

recv.disconnect()
