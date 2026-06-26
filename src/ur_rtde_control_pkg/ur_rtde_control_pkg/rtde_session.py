"""
RTDE Session — 单连接门面，管理 UR5 RTDE 连接上 servoJ / IK 的互斥访问。

支持三种 IK 求解器，通过 ik_solver_type 参数切换:
  - "local"  : Python 本地 Newton-Raphson (零依赖, 默认)
  - "ur_rtde": UR5 内置 getInverseKinematics
  - "trac_ik": TRAC-IK 求解器 (需编译安装后使用)

用法::

    sess = RTDESession("192.168.10.174", ik_solver_type="local")
    sess.connect()
    q = sess.solve_ik(target, q_near)
    t_start = sess.begin_servo_cycle()
    sess.servo_j(q, ...)
    sess.end_servo_cycle(t_start)
"""

import math
import threading
import time

from .ur5_ik_solver import ur5_ik

# 可选依赖: TRAC-IK
try:
    from trac_ik_python.trac_ik import IK as TracIK
except ImportError:
    TracIK = None


class RTDESession:
    """Facade over a single RTDE connection to a UR5 controller."""

    def __init__(self, robot_ip: str, accel: float = 1.2,
                 reconnect_attempts: int = 5, reconnect_delay: float = 3.0,
                 ik_solver_type: str = "local",
                 logger=None):
        self._robot_ip = robot_ip
        self._accel = accel
        self._reconnect_attempts = reconnect_attempts
        self._reconnect_delay = reconnect_delay
        self._ik_solver_type = ik_solver_type
        self._log = logger

        # TRAC-IK solver instance (lazy init in solve_ik)
        self._trac_ik_solver = None

        self._ctrl = None   # RTDEControlInterface (servoJ + IK 共用)
        self._recv = None   # RTDEReceiveInterface (只读)
        self._lock = threading.RLock()
        self._servo_active = False

    # ── connection ────────────────────────────────────────────

    def connect(self) -> bool:
        with self._lock:
            if self._ctrl is not None and self._ctrl.isConnected():
                self._ctrl.disconnect()
            self._ctrl = None
            self._recv = None
            self._servo_active = False

        try:
            import rtde_control
            import rtde_receive
        except ImportError as e:
            if self._log:
                self._log.fatal(f"ur-rtde not installed: {e}")
            raise

        for attempt in range(1, self._reconnect_attempts + 1):
            try:
                new_ctrl = rtde_control.RTDEControlInterface(self._robot_ip)
                new_recv = rtde_receive.RTDEReceiveInterface(self._robot_ip)
                if new_ctrl.isConnected():
                    with self._lock:
                        self._ctrl = new_ctrl
                        self._recv = new_recv
                        self._servo_active = False
                    if self._log:
                        self._log.info(f"RTDE connected to {self._robot_ip}")
                    return True
            except Exception as e:
                if self._log:
                    self._log.warning(
                        f"RTDE connect attempt {attempt}/{self._reconnect_attempts} "
                        f"failed: {e}")
            if attempt < self._reconnect_attempts:
                time.sleep(self._reconnect_delay)

        if self._log:
            self._log.error(
                f"RTDE connection failed after {self._reconnect_attempts} attempts")
        return False

    @property
    def connected(self) -> bool:
        with self._lock:
            return self._ctrl is not None and self._ctrl.isConnected()

    def disconnect(self):
        with self._lock:
            self._servo_active = False
            if self._ctrl is not None:
                try:
                    self._ctrl.servoStop(self._accel)
                except Exception:
                    pass
                try:
                    self._ctrl.disconnect()
                except Exception:
                    pass
                self._ctrl = None
            if self._recv is not None:
                try:
                    self._recv.disconnect()
                except Exception:
                    pass
                self._recv = None

    # ── state queries ─────────────────────────────────────────

    def get_actual_q(self) -> list[float] | None:
        with self._lock:
            recv = self._recv
        if recv is None:
            return None
        try:
            q = recv.getActualQ()
            if q is not None and len(q) >= 6:
                return list(q[:6])
        except Exception:
            pass
        return None

    def get_actual_tcp_pose(self) -> list[float] | None:
        with self._lock:
            recv = self._recv
        if recv is None:
            return None
        try:
            tcp = recv.getActualTCPPose()
            if tcp is not None and len(tcp) >= 6:
                return list(tcp[:6])
        except Exception:
            pass
        return None

    # ── IK ────────────────────────────────────────────────────

    def solve_ik(self, cart_target: list[float], q_near: list[float],
                 max_error: float = 0.0) -> list[float] | None:
        """
        Compute inverse kinematics. 根据 ik_solver_type 分发:

        - "local"  : Python 本地 Newton-Raphson (默认)
        - "ur_rtde": UR5 控制器内置 IK
        - "trac_ik": TRAC-IK 求解器

        Returns:
            joint angles [q1..q6] or None on failure.
        """
        solver = self._ik_solver_type

        if solver == "trac_ik":
            return self._solve_trac_ik(cart_target, q_near)

        if solver == "ur_rtde":
            return self._solve_ur_rtde(cart_target, q_near, max_error)

        # default: "local"
        q_result = ur5_ik(cart_target, list(q_near[:6]))
        if q_result is not None:
            return q_result
        if self._log:
            self._log.warning("Local IK solver failed to converge")
        return None

    # ── solver backends ──────────────────────────────────────

    def _solve_local(self, cart_target, q_near):
        """Local Newton-Raphson IK."""
        return ur5_ik(cart_target, list(q_near[:6]))

    def _solve_ur_rtde(self, cart_target, q_near, max_error):
        """UR5 built-in IK via getInverseKinematics."""
        with self._lock:
            ctrl = self._ctrl
            if ctrl is None or not ctrl.isConnected():
                if self._log:
                    self._log.warning("solve_ik (ur_rtde): not connected")
                return None
            if self._servo_active:
                try:
                    ctrl.servoStop(self._accel)
                except Exception:
                    pass
                self._servo_active = False
            q_result = ctrl.getInverseKinematics(
                cart_target, list(q_near[:6]), max_error, max_error)
            if q_result is None or len(q_result) < 6:
                try:
                    ctrl.stopScript()
                except Exception:
                    pass
                q_result = ctrl.getInverseKinematics(
                    cart_target, list(q_near[:6]), max_error, max_error)
            if q_result is not None and len(q_result) >= 6:
                return list(q_result[:6])
            return None

    def _solve_trac_ik(self, cart_target, q_near):
        """TRAC-IK solver."""
        if TracIK is None:
            if self._log:
                self._log.error(
                    "TRAC-IK not installed. "
                    "Build from source: https://github.com/traclabs/trac_ik "
                    "or switch ik_solver_type to 'local' in config.")
            return None

        if self._trac_ik_solver is None:
            try:
                self._trac_ik_solver = TracIK(
                    "base_link",       # base frame
                    "tool0",           # tip frame
                    timeout=0.005,     # 5ms timeout
                    epsilon=1e-4,      # position tolerance
                    solve_type="Speed",  # or "Distance", "Manipulation1", "Manipulation2"
                )
            except Exception as e:
                if self._log:
                    self._log.error(f"Failed to init TRAC-IK: {e}")
                return None

        x, y, z = cart_target[0], cart_target[1], cart_target[2]
        rx, ry, rz = cart_target[3], cart_target[4], cart_target[5]

        # TRAC-IK takes quaternion, not axis-angle — convert
        angle = math.sqrt(rx*rx + ry*ry + rz*rz)
        if angle < 1e-12:
            qx, qy, qz, qw = 0.0, 0.0, 0.0, 1.0
        else:
            half = angle / 2.0
            s = math.sin(half) / angle
            qx = rx * s
            qy = ry * s
            qz = rz * s
            qw = math.cos(half)

        try:
            result = self._trac_ik_solver.get_ik(
                list(q_near[:6]), x, y, z, qx, qy, qz, qw)
            if result is not None and len(result) >= 6:
                return list(result[:6])
        except Exception as e:
            if self._log:
                self._log.warning(f"TRAC-IK solve failed: {e}")
        return None

    # ── servoJ real-time cycle ────────────────────────────────

    def begin_servo_cycle(self) -> float:
        """
        Start a real-time servo period.

        Must be paired with :meth:`end_servo_cycle`.
        """
        with self._lock:
            return self._ctrl.initPeriod()

    def servo_j(self, q: list[float], speed: float, accel: float,
                time_s: float, lookahead: float, gain: float) -> bool:
        """
        Send a servoJ command. 调用后 _servo_active 标记为 True。
        """
        with self._lock:
            ok = self._ctrl.servoJ(q, speed, accel, time_s, lookahead, gain)
            if ok:
                self._servo_active = True
            return ok

    def end_servo_cycle(self, t_start: float):
        with self._lock:
            self._ctrl.waitPeriod(t_start)

    def stop_servo(self):
        """显式停止实时伺服并清除标记。"""
        with self._lock:
            if self._ctrl is not None:
                try:
                    self._ctrl.servoStop(self._accel * 5.0)
                except Exception:
                    pass
            self._servo_active = False

    def is_servo_active(self) -> bool:
        return self._servo_active
