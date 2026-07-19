import numpy as np
from numba import njit


@njit(fastmath=True, nogil=True)
def _fast_ekf_predict(X, P, F, Q):
    X[:] = F @ X
    P[:] = F @ P @ F.T + Q


@njit(fastmath=True, nogil=True)
def _fast_ekf_update_inplace(X, P, H, R, Y, I, mahalanobis_threshold=1000.0):
    S = H @ P @ H.T + R
    S_inv_Y = np.linalg.solve(S, Y)
    mahalanobis_sq = np.dot(Y, S_inv_Y)
    if mahalanobis_sq > mahalanobis_threshold:
        return False
    K = np.linalg.solve(S.T, (P @ H.T).T).T
    X[:] = X + K @ Y
    I_KH = I - K @ H
    P[:] = I_KH @ P @ I_KH.T + K @ R @ K.T
    return True


class Kalman6D:
    """15D 纯滤波器 — 6D 物体位姿 + 3D 传感器间偏移。

    State X (15):
      [x, vx, y, vy, z, vz, roll, vroll, pitch, vpitch, yaw, vyaw, ox, oy, oz]

    Measurement sources:
      update_6d(pos, quat)  — FoundationPose 6D pose (camera frame)
      update_rotation(quat) — FoundationPose rotation only (camera frame)
      update_xyz(pos)       — Cutie+mask+depth 3D point (camera frame)
    """

    def __init__(self, init_pos: np.ndarray, init_quat: np.ndarray,
                 min_updates: int = 10):
        init_euler = self.quat_to_euler(init_quat)

        self.X = np.zeros(15, dtype=np.float64)
        self.X[0], self.X[2], self.X[4] = init_pos[0], init_pos[1], init_pos[2]
        self.X[6], self.X[8], self.X[10] = init_euler[0], init_euler[1], init_euler[2]
        # offset states [12:15] initialized to zero

        self.P = np.eye(15, dtype=np.float64)
        for i in range(0, 12, 2):
            self.P[i, i] = 0.1
        for i in range(1, 12, 2):
            self.P[i, i] = 1.0
        self.P[12, 12] = 0.01
        self.P[13, 13] = 0.01
        self.P[14, 14] = 0.01

        self.F = np.eye(15, dtype=np.float64)
        self.Q = np.zeros((15, 15), dtype=np.float64)
        self.H_6d = np.zeros((6, 15), dtype=np.float64)
        for i in range(6):
            self.H_6d[i, i * 2] = 1.0
        self.R_6d = np.zeros((6, 6), dtype=np.float64)
        self.I_15 = np.eye(15, dtype=np.float64)

        # DETECTING 阶段: 速度状态从 0 收敛前抑制对外发布
        self.update_count = 0
        self.MIN_UPDATES = min_updates

        self._warmup_jit()

    # ---------------------------------------------------------------
    #  Predict
    # ---------------------------------------------------------------

    def predict(self, dt: float,
                pos_noise_xy: float = 1e-3, pos_noise_z: float = 1e-3,
                vel_noise_xy: float = 0.1, vel_noise_z: float = 0.1,
                rot_noise: float = 1e-2, rot_vel_noise: float = 0.1,
                offset_noise: float = 1e-6):
        self.F.fill(0.0)
        for i in range(6):
            b = i * 2
            self.F[b, b] = 1.0
            self.F[b, b + 1] = dt
            self.F[b + 1, b + 1] = 1.0
        self.F[12, 12] = self.F[13, 13] = self.F[14, 14] = 1.0

        self.Q.fill(0.0)
        qp_xy = (pos_noise_xy ** 2) * (dt ** 3) / 3.0
        qc_xy = (pos_noise_xy ** 2) * (dt ** 2) / 2.0
        qv_xy = (vel_noise_xy ** 2) * dt
        qp_z = (pos_noise_z ** 2) * (dt ** 3) / 3.0
        qc_z = (pos_noise_z ** 2) * (dt ** 2) / 2.0
        qv_z = (vel_noise_z ** 2) * dt
        qr = (rot_noise * dt) ** 2
        qvr = (rot_vel_noise * dt) ** 2

        self.Q[0, 0] = qp_xy; self.Q[1, 1] = qv_xy
        self.Q[0, 1] = qc_xy; self.Q[1, 0] = qc_xy
        self.Q[2, 2] = qp_xy; self.Q[3, 3] = qv_xy
        self.Q[2, 3] = qc_xy; self.Q[3, 2] = qc_xy
        self.Q[4, 4] = qp_z;  self.Q[5, 5] = qv_z
        self.Q[4, 5] = qc_z;  self.Q[5, 4] = qc_z

        for i in range(3):
            idx = 6 + i * 2
            self.Q[idx, idx] = qr
            self.Q[idx + 1, idx + 1] = qvr

        self.Q[12, 12] = self.Q[13, 13] = self.Q[14, 14] = offset_noise

        _fast_ekf_predict(self.X, self.P, self.F, self.Q)

    # ---------------------------------------------------------------
    #  Update — FoundationPose rotation only (RPY)
    # ---------------------------------------------------------------

    def update_rotation(self, z_quat: np.ndarray, meas_noise_rot: float = 1e-2):
        z_euler = self.quat_to_euler(z_quat)
        Z = np.array([z_euler[0], z_euler[1], z_euler[2]], dtype=np.float64)

        H_rot = np.zeros((3, 15), dtype=np.float64)
        H_rot[0, 6] = 1.0
        H_rot[1, 8] = 1.0
        H_rot[2, 10] = 1.0

        R_rot = (meas_noise_rot ** 2) * np.eye(3, dtype=np.float64)

        Y = Z - H_rot @ self.X
        for i in range(3):
            while Y[i] > np.pi:
                Y[i] -= 2.0 * np.pi
            while Y[i] < -np.pi:
                Y[i] += 2.0 * np.pi

        _fast_ekf_update_inplace(self.X, self.P, H_rot, R_rot, Y, self.I_15)
        self.update_count += 1

    # ---------------------------------------------------------------
    #  Update — FoundationPose 6D (pos + rot)
    #    FP measures mesh origin, no offset involved
    # ---------------------------------------------------------------

    def update_6d(self, z_pos: np.ndarray, z_quat: np.ndarray,
                  meas_noise_xyz: float = 0.01,
                  meas_noise_rot: float = 0.01):
        z_euler = self.quat_to_euler(z_quat)
        Z = np.array([z_pos[0], z_pos[1], z_pos[2],
                      z_euler[0], z_euler[1], z_euler[2]], dtype=np.float64)

        self.R_6d.fill(0.0)
        self.R_6d[0, 0] = self.R_6d[1, 1] = self.R_6d[2, 2] = meas_noise_xyz ** 2
        self.R_6d[3, 3] = self.R_6d[4, 4] = self.R_6d[5, 5] = meas_noise_rot ** 2

        Y = Z - self.H_6d @ self.X
        for i in range(3, 6):
            while Y[i] > np.pi:
                Y[i] -= 2.0 * np.pi
            while Y[i] < -np.pi:
                Y[i] += 2.0 * np.pi

        _fast_ekf_update_inplace(self.X, self.P, self.H_6d, self.R_6d, Y, self.I_15)
        self.update_count += 1

    # ---------------------------------------------------------------
    #  Update — Cutie 3D position  (x+ox, y+oy, z+oz)
    # ---------------------------------------------------------------

    def update_xyz(self, z_pos: np.ndarray,
                   meas_noise_xy: float = 3e-3,
                   meas_noise_z: float = 3e-2):
        Z = np.array([z_pos[0], z_pos[1], z_pos[2]], dtype=np.float64)

        H_xyz = np.zeros((3, 15), dtype=np.float64)
        H_xyz[0, 0] = 1.0;  H_xyz[0, 12] = 1.0
        H_xyz[1, 2] = 1.0;  H_xyz[1, 13] = 1.0
        H_xyz[2, 4] = 1.0;  H_xyz[2, 14] = 1.0

        R_xyz = np.diag(np.array([meas_noise_xy ** 2,
                                   meas_noise_xy ** 2,
                                   meas_noise_z ** 2], dtype=np.float64))

        Y = Z - H_xyz @ self.X
        _fast_ekf_update_inplace(self.X, self.P, H_xyz, R_xyz, Y,
                                 np.eye(15, dtype=np.float64))
        self.update_count += 1

    # ---------------------------------------------------------------
    #  Output
    # ---------------------------------------------------------------

    def is_ready(self) -> bool:
        """DETECTING 阶段结束后返回 True，允许对外发布预测."""
        return self.update_count >= self.MIN_UPDATES

    def get_state(self) -> tuple[np.ndarray, np.ndarray]:
        pos = np.array([self.X[0], self.X[2], self.X[4]], dtype=np.float64)
        euler = np.array([self.X[6], self.X[8], self.X[10]], dtype=np.float64)
        return pos, self.euler_to_quat(euler)

    # ---------------------------------------------------------------
    #  JIT warm-up
    # ---------------------------------------------------------------

    def _warmup_jit(self):
        _fast_ekf_predict(self.X, self.P, self.F, self.Q)
        Y6 = np.zeros(6, dtype=np.float64)
        _fast_ekf_update_inplace(self.X, self.P, self.H_6d,
                                 np.eye(6, dtype=np.float64), Y6, self.I_15)

    # ---------------------------------------------------------------
    #  Static math
    # ---------------------------------------------------------------

    @staticmethod
    def quat_to_euler(quat: np.ndarray) -> np.ndarray:
        x, y, z, w = quat
        t0 = +2.0 * (w * x + y * z)
        t1 = +1.0 - 2.0 * (x * x + y * y)
        roll = np.arctan2(t0, t1)
        t2 = +2.0 * (w * y - z * x)
        t2 = np.clip(t2, -1.0, 1.0)
        pitch = np.arcsin(t2)
        t3 = +2.0 * (w * z + x * y)
        t4 = +1.0 - 2.0 * (y * y + z * z)
        yaw = np.arctan2(t3, t4)
        return np.array([roll, pitch, yaw], dtype=np.float64)

    @staticmethod
    def euler_to_quat(euler: np.ndarray) -> np.ndarray:
        roll, pitch, yaw = euler
        cy = np.cos(yaw * 0.5); sy = np.sin(yaw * 0.5)
        cp = np.cos(pitch * 0.5); sp = np.sin(pitch * 0.5)
        cr = np.cos(roll * 0.5); sr = np.sin(roll * 0.5)
        w = cr * cp * cy + sr * sp * sy
        x = sr * cp * cy - cr * sp * sy
        y = cr * sp * cy + sr * cp * sy
        z = cr * cp * sy - sr * sp * cy
        return np.array([x, y, z, w], dtype=np.float64)
