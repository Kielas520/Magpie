import os
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool
from std_msgs.msg import String

from gripper_pkg.robotiq_2f140_agent import Robotiq2F140Agent


class Robotiq2F140Node(Node):
    def __init__(self):
        super().__init__('robotiq_2f140_node')

        self.declare_parameter('serial_port', '/dev/ttyUSB0')
        self.declare_parameter('baudrate', 115200)
        self.declare_parameter('slave_address', 9)
        self.declare_parameter('speed', 128)
        self.declare_parameter('force', 128)
        self.declare_parameter('grip_position', 200)
        self.declare_parameter('retry_interval', 2.0)

        self.serial_port = self.get_parameter('serial_port').get_parameter_value().string_value
        self.baudrate = self.get_parameter('baudrate').get_parameter_value().integer_value
        self.slave_address = self.get_parameter('slave_address').get_parameter_value().integer_value
        self.default_speed = self.get_parameter('speed').get_parameter_value().integer_value
        self.default_force = self.get_parameter('force').get_parameter_value().integer_value
        self.grip_position = self.get_parameter('grip_position').get_parameter_value().integer_value
        retry_interval = self.get_parameter('retry_interval').get_parameter_value().double_value

        self.gripper = None
        self.is_activated = False
        self._try_connect()

        if self.gripper is None:
            self.get_logger().warning(
                f'串口 {self.serial_port} 未就绪，每 {retry_interval}s 重试...'
            )
            self.retry_timer = self.create_timer(retry_interval, self._try_connect)

        self.status_pub = self.create_publisher(String, '/gripper_status', 10)
        self.status_timer = self.create_timer(1.0, self._publish_status)

        self.subscription = self.create_subscription(
            Bool,
            '/gripper',
            self.gripper_callback,
            10,
        )

        self.get_logger().info('节点已启动，发送 true=夹取 false=释放')

    def _try_connect(self):
        if self.gripper is not None:
            return
        if not os.path.exists(self.serial_port):
            return
        try:
            self.gripper = Robotiq2F140Agent(
                self.serial_port, self.baudrate, self.slave_address)
            self.get_logger().info(
                f'Robotiq 2F-140 已连接 | {self.serial_port} @ {self.baudrate}')
            if hasattr(self, 'retry_timer'):
                self.retry_timer.cancel()
            self.activate_gripper()
        except Exception as e:
            self.get_logger().warning(f'连接夹爪失败: {e}')

    def activate_gripper(self):
        max_attempts = 2
        timeout = 1.0

        for attempt in range(max_attempts):
            try:
                self.gripper.activate()
                self.get_logger().info(
                    f'发送激活命令 (rACT=1)，第{attempt+1}次尝试')

                poll_interval = 0.05
                elapsed = 0.0
                gFLT, gSTA = 0, 0
                while elapsed < timeout:
                    time.sleep(poll_interval)
                    elapsed += poll_interval
                    st = self.gripper.get_status()
                    if not st:
                        self.get_logger().warning('读取状态失败，重试...')
                        continue

                    gACT = st['gACT']
                    gSTA = st['gSTA']
                    gFLT = st['gFLT']
                    gPO = st['gPO']
                    self.get_logger().info(
                        f'状态: ACT={gACT} GTO={st["gGTO"]} '
                        f'STA={gSTA} FLT={gFLT} '
                        f'位置={gPO}')

                    if gACT == 1 and gSTA in (2, 3) and gFLT == 0:
                        self.is_activated = True
                        self.get_logger().info(f'✓ 夹爪激活成功 (gSTA={gSTA}, 可操作)')
                        self.gripper.release(speed=self.default_speed,
                                              force=self.default_force)
                        self.get_logger().info('初始化：夹爪已打开')
                        return

                    if gFLT != 0:
                        self.get_logger().warning(
                            f'激活中检测到故障 FLT={gFLT}，将重试激活序列')
                        break

                if gFLT == 0:
                    self.get_logger().warning(
                        f'激活超时 ({timeout}s)，当前 gSTA={gSTA}')

                self.get_logger().info('尝试清除故障...')
                self.gripper.deactivate()
                time.sleep(0.15)

            except Exception as e:
                self.get_logger().error(f'激活过程异常: {e}')
                time.sleep(0.2)

        self.is_activated = False
        self.get_logger().error(
            f'夹爪激活失败，已尝试 {max_attempts} 次。'
            '请检查 24V 电源是否接通')

    def _publish_status(self):
        if self.gripper is None:
            return
        try:
            st = self.gripper.get_status()
            if st:
                gACT = st["gACT"]
                gGTO = st["gGTO"]
                gSTA = st["gSTA"]
                gFLT = st["gFLT"]
                gPO = st["gPO"]
                gCU = st["gCU"]
                was_activated = self.is_activated
                self.is_activated = (gACT == 1 and gSTA in (2, 3) and gFLT == 0)
                if was_activated and not self.is_activated and gACT == 0 and gFLT == 0:
                    self.get_logger().info('检测到夹爪自动掉激活，尝试保持激活...')
                    try:
                        self.gripper.activate()
                        time.sleep(0.05)
                        st2 = self.gripper.get_status()
                        if st2 and st2.get('gACT') == 1:
                            self.is_activated = True
                            self.get_logger().info('已自动保持激活状态')
                    except Exception:
                        pass
                msg = String()
                msg.data = (f'ACT={gACT} GTO={gGTO} '
                            f'STA={gSTA} FLT={gFLT} '
                            f'位置={gPO} 电流={gCU}')
                self.status_pub.publish(msg)
        except Exception:
            pass

    def gripper_callback(self, msg: Bool):
        if self.gripper is None:
            self.get_logger().warning('夹爪未连接，忽略指令')
            return

        try:
            if msg.data:
                self.get_logger().info(
                    f'夹取 (pos={self.grip_position} spd={self.default_speed} '
                    f'force={self.default_force})')
                self.gripper.grip(position=self.grip_position,
                                  speed=self.default_speed,
                                  force=self.default_force)
            else:
                self.get_logger().info('释放 (pos=0)')
                self.gripper.release(speed=self.default_speed,
                                      force=self.default_force)

            time.sleep(0.3)
            st = self.gripper.get_status()
            if st:
                gACT = st["gACT"]
                gGTO = st["gGTO"]
                gSTA = st["gSTA"]
                gFLT = st["gFLT"]
                gPO = st["gPO"]
                gCU = st["gCU"]
                self.get_logger().info(
                    f'执行后: ACT={gACT} GTO={gGTO} '
                    f'STA={gSTA} FLT={gFLT} '
                    f'实位={gPO} 电流={gCU}')
        except Exception as e:
            self.get_logger().error(f'夹爪通信失败: {e}')


    def destroy_node(self):
        if hasattr(self, 'retry_timer') and self.retry_timer is not None:
            self.retry_timer.cancel()
        if hasattr(self, 'gripper') and self.gripper is not None:
            try:
                self.gripper.close()
            except Exception:
                pass
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = Robotiq2F140Node()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
