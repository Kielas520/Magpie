#!/usr/bin/env python3
"""UR5 TCP 位姿读取测试。

用法:
  source install/setup.bash
  python3 tools/test_ur5_tcp.py
"""

import time, math
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.duration import Duration
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import JointState
import tf2_ros


class UR5TcpReader(Node):
    def __init__(self):
        super().__init__('ur5_tcp_reader')
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self._joint_msg = None
        self._joint_sub = self.create_subscription(
            JointState, '/joint_states', self._joint_cb, 10)

    def _joint_cb(self, msg):
        self._joint_msg = msg

    def wait_for_tcp(self, timeout_sec=10.0) -> bool:
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.5)
            if self.tf_buffer.can_transform('base_link', 'tool0', Time(), timeout=Duration(seconds=0.5)):
                return True
        return False

    def get_tcp_pose(self) -> TransformStamped | None:
        try:
            return self.tf_buffer.lookup_transform(
                'base_link', 'tool0', Time())
        except Exception as e:
            return None

    def print_status(self):
        for _ in range(5):
            rclpy.spin_once(self, timeout_sec=0.1)
        tcp = self.get_tcp_pose()
        if tcp is None:
            print("[TCP] tool0 位姿不可用")
        else:
            q = tcp.transform.rotation
            r, p, y = self._quat_to_rpy(q.x, q.y, q.z, q.w)
            print(f"[TCP] tool0 (base_link):")
            print(f"  x={tcp.transform.translation.x:.4f}  y={tcp.transform.translation.y:.4f}  z={tcp.transform.translation.z:.4f}")
            print(f"  q=({q.x:.4f}, {q.y:.4f}, {q.z:.4f}, {q.w:.4f})")
            print(f"  RPY=({math.degrees(r):.1f}, {math.degrees(p):.1f}, {math.degrees(y):.1f}) deg")

        if self._joint_msg:
            print("[JNT] 关节角 (deg):")
            for name, pos in zip(self._joint_msg.name, self._joint_msg.position):
                print(f"  {name:<30s} {math.degrees(pos):8.3f}")
        else:
            print("[JNT] 无 /joint_states")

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
        print("等待 UR 驱动就绪...")
        if not reader.wait_for_tcp(timeout_sec=10.0):
            print("[FAIL] 10s 内未收到 base_link→tool0 TF，请确认 UR 驱动已启动")
            return

        reader.print_status()
    except KeyboardInterrupt:
        pass
    finally:
        reader.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
