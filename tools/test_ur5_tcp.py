#!/usr/bin/env python3
"""UR5 TCP 位姿读取测试 — 检测 UR 驱动是否就绪并读取 tool0 位姿和关节角。

用法:
  python3 tools/test_ur5_tcp.py
"""

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.duration import Duration
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import JointState
import tf2_ros
import math


class UR5TcpReader(Node):
    def __init__(self):
        super().__init__('ur5_tcp_reader')
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self._joint_positions = {}
        self._joint_msg = None
        self._joint_sub = self.create_subscription(
            JointState, '/joint_states', self._joint_cb, 10)

    def _joint_cb(self, msg):
        self._joint_msg = msg
        for name, pos in zip(msg.name, msg.position):
            self._joint_positions[name] = pos

    def get_tcp_pose(self) -> TransformStamped | None:
        try:
            return self.tf_buffer.lookup_transform(
                'base_link', 'tool0', Time(), timeout=Duration(seconds=2.0))
        except Exception as e:
            self.get_logger().error(f"TF lookup failed (base_link→tool0): {e}")
            return None

    def print_status(self):
        tcp = self.get_tcp_pose()
        print()
        if tcp is None:
            print("[TCP] ❌ tool0 位姿不可用 — UR 驱动是否已启动?")
        else:
            q = tcp.transform.rotation
            r, p, y = self._quat_to_rpy(q.x, q.y, q.z, q.w)
            print(f"[TCP] ✅ tool0 位姿 (base_link 系):")
            print(f"      x={tcp.transform.translation.x:.4f}  y={tcp.transform.translation.y:.4f}  z={tcp.transform.translation.z:.4f}")
            print(f"      q=({q.x:.4f}, {q.y:.4f}, {q.z:.4f}, {q.w:.4f})")
            print(f"      RPY=({math.degrees(r):.1f}°, {math.degrees(p):.1f}°, {math.degrees(y):.1f}°)")

        if self._joint_msg:
            ur_joints = [n for n in self._joint_msg.name
                         if n.startswith('shoulder') or n.startswith('elbow')
                         or n.startswith('wrist')]
            if ur_joints:
                print(f"[JNT] 关节角 (deg):")
                for name, pos in zip(self._joint_msg.name, self._joint_msg.position):
                    print(f"      {name:<30s} {math.degrees(pos):8.3f}°")
        else:
            print("[JNT] ❌ 无 /joint_states")

    @staticmethod
    def _quat_to_rpy(x, y, z, w):
        sinr = 2.0 * (w * x + y * z)
        cosr = 1.0 - 2.0 * (x * x + y * y)
        roll = math.atan2(sinr, cosr)
        sinp = 2.0 * (w * y - z * x)
        pitch = math.asin(max(-1.0, min(1.0, sinp)))
        siny = 2.0 * (w * z + x * y)
        cosy = 1.0 - 2.0 * (y * y + z * z)
        yaw = math.atan2(siny, cosy)
        return roll, pitch, yaw


def main():
    rclpy.init()
    reader = UR5TcpReader()

    try:
        print("=" * 60)
        print("UR5 TCP 位姿读取测试")
        print("=" * 60)
        print("等待 UR 驱动就绪...")
        print()

        import time
        time.sleep(2.0)
        rclpy.spin_once(reader, timeout_sec=0.5)

        reader.print_status()

    except KeyboardInterrupt:
        pass
    finally:
        reader.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
