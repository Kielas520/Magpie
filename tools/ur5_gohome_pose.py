#!/usr/bin/env python3
"""
示教 home 位姿 — 读取 UR5 当前关节角，写入 ur_rtde_controller.yaml。

用法:
  python3 tools/teach_home.py [robot_ip]

默认 ip=192.168.10.174
"""

import math
import sys
import os

ROBOT_IP = sys.argv[1] if len(sys.argv) > 1 else "192.168.10.174"

try:
    import rtde_receive
except ImportError:
    print("\u274c ur-rtde not installed. 请先安装: pip install ur-rtde")
    sys.exit(1)

print(f"\U0001f50c 连接 UR5 @ {ROBOT_IP} ...")
try:
    recv = rtde_receive.RTDEReceiveInterface(ROBOT_IP)
except Exception as e:
    print(f"\u274c 连接失败: {e}")
    sys.exit(1)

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

# 生成 yaml 行
yaml_line = f"    home_joint_positions: [{q_rad[0]:.4f}, {q_rad[1]:.4f}, {q_rad[2]:.4f}, {q_rad[3]:.4f}, {q_rad[4]:.4f}, {q_rad[5]:.4f}]"

# 尝试自动更新 yaml
repo_root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
yaml_path = os.path.join(repo_root, "src", "ur_rtde_control_pkg", "config", "ur_rtde_controller.yaml")

try:
    with open(yaml_path, "r") as f:
        lines = f.readlines()

    updated = False
    for i, line in enumerate(lines):
        if line.strip().startswith("home_joint_positions:"):
            lines[i] = yaml_line + "\n"
            updated = True
            break

    if updated:
        with open(yaml_path, "w") as f:
            f.writelines(lines)
        print(f"\u2705 已写入 {yaml_path}")
        print(f"   {yaml_line}")
    else:
        print("\u26a0\ufe0f 请手动将以下行加入 ur_rtde_controller.yaml:")
        print(f"   {yaml_line}")
except FileNotFoundError:
    print(f"\u26a0\ufe0f 找不到 {yaml_path}")
    print(f"   请手动将以下行加入 ur_rtde_controller.yaml:")
    print(f"   {yaml_line}")

recv.disconnect()
