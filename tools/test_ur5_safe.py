#!/usr/bin/env python3
"""UR5 安全测试脚本：小范围移动 + 夹爪开合 + 速度控制。

前提：full_pipeline_ur5.launch.py 已启动。

安全设计：
  - 速度默认 20（满速 100），通过 velocity_scale_factor 控制
  - 每次移动限制在 ±5cm 内（相对当前位置）
  - 保持当前姿态不变，只平移
  - 每步需按 Enter 确认
  - gripper 测试独立，不混入移动流程

用法:
  python3 tools/test_ur5_safe.py
  python3 tools/test_ur5_safe.py --speed 30   # 30% 速度
"""

import sys
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.time import Time
from rclpy.duration import Duration
from rcl_interfaces.srv import SetParameters
from rcl_interfaces.msg import Parameter as ParameterMsg
from geometry_msgs.msg import PoseStamped, Point, Quaternion
from std_msgs.msg import Bool
from baige_interfaces.action import ExecutePose
import tf2_ros
import math

MAX_DELTA_XYZ = 0.05   # 单次最大位移 5cm
FULL_VEL_SCALE = 2.5    # speed=100 对应的 velocity_scale_factor

SPEED_TABLE = {
    10:  "极慢（调试用）",
    20:  "慢速（推荐测试）",
    30:  "中低速",
    50:  "中速",
    70:  "中高速",
    100: "满速（⚠ 小心）",
}


def _quat_to_rpy(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    sinr = 2.0 * (w * x + y * z)
    cosr = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr, cosr)
    sinp = 2.0 * (w * y - z * x)
    pitch = math.asin(max(-1.0, min(1.0, sinp)))
    siny = 2.0 * (w * z + x * y)
    cosy = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny, cosy)
    return roll, pitch, yaw


class UR5SafeTester(Node):
    def __init__(self, speed=20):
        super().__init__('ur5_safe_tester')
        self._action_client = ActionClient(self, ExecutePose, '/execute_pose')
        self._gripper_pub = self.create_publisher(Bool, '/gripper', 10)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # 速度参数客户端：直接操作 RTJ_node 的 velocity_scale_factor
        self._speed_param_client = self.create_client(
            SetParameters,
            '/RTJ_node/set_parameters',
        )

        self._speed = self._clamp_speed(speed)
        self._set_speed(self._speed)
        self.get_logger().info(
            f"UR5 Safe Tester started. 速度={self._speed}/100 (vel_scale={self._to_vel_scale(self._speed):.2f})"
        )

    @staticmethod
    def _clamp_speed(v):
        return max(1, min(100, int(v)))

    @staticmethod
    def _to_vel_scale(speed):
        return speed / 100.0 * FULL_VEL_SCALE

    def _set_speed(self, speed):
        """动态设置 RTJ_node 的 velocity_scale_factor 参数。"""
        vel = self._to_vel_scale(speed)
        p = ParameterMsg()
        p.name = 'velocity_scale_factor'
        p.value.type = 3  # PARAMETER_DOUBLE
        p.value.double_value = float(vel)

        req = SetParameters.Request()
        req.parameters = [p]

        if not self._speed_param_client.wait_for_service(timeout_sec=2.0):
            self.get_logger().warn("无法连接 RTJ_node/set_parameters 服务，速度未更新")
            return

        future = self._speed_param_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)
        if future.done() and future.result() is not None:
            results = future.result().results
            if all(r.successful for r in results):
                label = SPEED_TABLE.get(speed, "")
                self._speed = speed
                self.get_logger().info(f"速度: {speed}/100 (vel_scale={vel:.3f}) {label}")
            else:
                self.get_logger().warn("速度参数设置部分失败")

    def set_speed(self, speed):
        self._set_speed(self._clamp_speed(speed))

    def get_current_pose(self) -> PoseStamped | None:
        try:
            tf = self.tf_buffer.lookup_transform(
                'base_link', 'tool0', Time(), timeout=Duration(seconds=2.0))
        except Exception as e:
            self.get_logger().error(f"无法获取 tool0 位姿: {e}")
            return None
        ps = PoseStamped()
        ps.header.frame_id = 'base_link'
        ps.header.stamp = self.get_clock().now().to_msg()
        ps.pose.position.x = tf.transform.translation.x
        ps.pose.position.y = tf.transform.translation.y
        ps.pose.position.z = tf.transform.translation.z
        ps.pose.orientation = tf.transform.rotation
        return ps

    def move_to(self, x, y, z, ori=None) -> bool:
        if not self._action_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error('/execute_pose action server 未就绪')
            return False

        cur = self.get_current_pose()
        if cur is None:
            return False

        target = PoseStamped()
        target.header.frame_id = 'base_link'
        target.header.stamp = self.get_clock().now().to_msg()
        target.pose.position.x = float(x)
        target.pose.position.y = float(y)
        target.pose.position.z = float(z)
        target.pose.orientation = ori if ori is not None else cur.pose.orientation

        dx = target.pose.position.x - cur.pose.position.x
        dy = target.pose.position.y - cur.pose.position.y
        dz = target.pose.position.z - cur.pose.position.z
        dist = math.sqrt(dx * dx + dy * dy + dz * dz)
        if dist > MAX_DELTA_XYZ * 2:
            self.get_logger().error(
                f"位移 ({dx:+.3f}, {dy:+.3f}, {dz:+.3f}) 超出安全范围，已拒绝"
            )
            return False

        goal = ExecutePose.Goal()
        goal.target_pose = target

        self.get_logger().info(
            f"目标: ({x:.4f}, {y:.4f}, {z:.4f})  "
            f"Δ=({dx:+.3f}, {dy:+.3f}, {dz:+.3f})  speed={self._speed}"
        )
        future = self._action_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        if not future.done():
            self.get_logger().error("Goal 发送超时")
            return False
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error("Goal 被拒绝")
            return False
        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future, timeout_sec=20.0)
        if not result_future.done():
            self.get_logger().error("执行超时")
            goal_handle.cancel_goal_async()
            return False
        result = result_future.result().result
        if result.success:
            self.get_logger().info("到达目标")
            return True
        self.get_logger().error(f"移动失败: {result.error_message}")
        return False

    def gripper_open(self):
        msg = Bool(); msg.data = False
        self._gripper_pub.publish(msg)
        self.get_logger().info("夹爪 → 张开")

    def gripper_close(self):
        msg = Bool(); msg.data = True
        self._gripper_pub.publish(msg)
        self.get_logger().info("夹爪 → 闭合")


def step_move_delta(tester: UR5SafeTester, dx=0.0, dy=0.0, dz=0.0):
    cur = tester.get_current_pose()
    if cur is None:
        return
    roll, pitch, yaw = _quat_to_rpy(cur.pose.orientation)
    print(f"\n当前位置: ({cur.pose.position.x:.4f}, {cur.pose.position.y:.4f}, {cur.pose.position.z:.4f})")
    print(f"当前姿态: RPY=({math.degrees(roll):.1f}°, {math.degrees(pitch):.1f}°, {math.degrees(yaw):.1f}°)")
    tx = cur.pose.position.x + dx
    ty = cur.pose.position.y + dy
    tz = cur.pose.position.z + dz
    print(f"目标位置: ({tx:.4f}, {ty:.4f}, {tz:.4f})  Δ=({dx:+.3f}, {dy:+.3f}, {dz:+.3f})")
    input("按 Enter 执行，Ctrl+C 退出...")
    tester.move_to(tx, ty, tz)


def menu(speed):
    print("\n" + "=" * 60)
    print(f"UR5 安全测试菜单    当前速度: {speed}/100")
    print("=" * 60)
    print("  1) 当前位姿")
    print("  2) X+ 5cm       3) X- 5cm")
    print("  4) Y+ 5cm       5) Y- 5cm")
    print("  6) Z+ 3cm       7) Z- 3cm")
    print("  8) 夹爪张开      9) 夹爪闭合")
    print("  s) 设置速度      0) 退出")
    print(f"  自定义: x,y,z  (范围 ±{MAX_DELTA_XYZ})")
    print("-" * 60)


def main():
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument('--speed', '-s', type=int, default=20,
                        help='速度 1-100 (默认 20, 满速 100)')
    args, _ = parser.parse_known_args()

    rclpy.init()
    tester = UR5SafeTester(speed=args.speed)

    try:
        while rclpy.ok():
            menu(tester._speed)
            choice = input("> ").strip()

            if choice == '0':
                break
            elif choice == '1':
                cur = tester.get_current_pose()
                if cur:
                    r, p, y = _quat_to_rpy(cur.pose.orientation)
                    print(f"tool0: pos=({cur.pose.position.x:.4f}, {cur.pose.position.y:.4f}, {cur.pose.position.z:.4f})")
                    print(f"       RPY=({math.degrees(r):.1f}, {math.degrees(p):.1f}, {math.degrees(y):.1f})°")
            elif choice == '2': step_move_delta(tester, dx=+MAX_DELTA_XYZ)
            elif choice == '3': step_move_delta(tester, dx=-MAX_DELTA_XYZ)
            elif choice == '4': step_move_delta(tester, dy=+MAX_DELTA_XYZ)
            elif choice == '5': step_move_delta(tester, dy=-MAX_DELTA_XYZ)
            elif choice == '6': step_move_delta(tester, dz=+0.03)
            elif choice == '7': step_move_delta(tester, dz=-0.03)
            elif choice == '8':
                tester.gripper_open()
            elif choice == '9':
                tester.gripper_close()
            elif choice.lower() == 's':
                try:
                    v = int(input(f"输入速度值 1-100 (当前 {tester._speed}): ").strip())
                    tester.set_speed(v)
                except ValueError:
                    print("无效输入")
            elif ',' in choice:
                parts = choice.split(',')
                if len(parts) == 3:
                    try:
                        dx = float(parts[0]); dy = float(parts[1]); dz = float(parts[2])
                        if abs(dx) > MAX_DELTA_XYZ or abs(dy) > MAX_DELTA_XYZ or abs(dz) > MAX_DELTA_XYZ:
                            print(f"超出单步限制 ±{MAX_DELTA_XYZ}m")
                            continue
                        step_move_delta(tester, dx, dy, dz)
                    except ValueError:
                        print("格式: x,y,z  如: 0.02,-0.01,0.03")
            else:
                print("无效选项")
    except KeyboardInterrupt:
        print("\n中断")
    finally:
        tester.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
