import numpy as np
from numba import njit

# ============================================================
# Numba JIT 编译的快速 EKF 核心 (纯矩阵运算，零拷贝)
# ============================================================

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
    """
    6D 卡尔曼滤波器 - 融合 Numba 加速与 ROS 工程化管线
    状态向量 X (12x1): [x, vx, y, vy, z, vz, roll, vroll, pitch, vpitch, yaw, vyaw]
    """

    def __init__(self, init_pos: np.ndarray, init_quat: np.ndarray,
                 predict_mode: str = "hybrid", 
                 manual_predict_time: float = 0.1):
        
        self.predict_mode = predict_mode
        self.manual_predict_time = manual_predict_time
        self.system_delay = 0.0
        
        self.frame_count = 1  
        self.DETECTING_THRESHOLD = 10  

        # ── 1. 状态向量与协方差初始化 ──
        # 将外部四元数转换为内部欧拉角进行初始化
        init_euler = self.quat_to_euler(init_quat)
        
        self.X = np.zeros(12, dtype=np.float64)
        self.X[0], self.X[2], self.X[4] = init_pos[0], init_pos[1], init_pos[2]
        self.X[6], self.X[8], self.X[10] = init_euler[0], init_euler[1], init_euler[2]

        self.P = np.eye(12, dtype=np.float64)
        for i in range(0, 12, 2):
            self.P[i, i] = 0.1     # 位置/角度初始不确定性
        for i in range(1, 12, 2):
            self.P[i, i] = 1.0     # 速度初始不确定性

        # ── 2. 预分配固定尺寸的矩阵内存 ──
        self.F = np.eye(12, dtype=np.float64)
        self.Q = np.zeros((12, 12), dtype=np.float64)
        self.H = np.zeros((6, 12), dtype=np.float64)
        self.R = np.zeros((6, 6), dtype=np.float64)
        self.I = np.eye(12, dtype=np.float64)

        # 观测矩阵 H (仅观测位移和角度，不观测速度)
        for i in range(6):
            self.H[i, i * 2] = 1.0  

        self._warmup_jit()

    def _warmup_jit(self):
        """预热 Numba，避免第一帧出现延迟毛刺"""
        _fast_ekf_predict(self.X, self.P, self.F, self.Q)
        dummy_Y = np.zeros(6, dtype=np.float64)
        dummy_R = np.eye(6, dtype=np.float64)
        _fast_ekf_update_inplace(self.X, self.P, self.H, dummy_R, dummy_Y, self.I)

    def predict(self, dt: float, 
                pos_noise_xy: float = 1e-3, pos_noise_z: float = 1e-3,
                vel_noise_xy: float = 0.1, vel_noise_z: float = 0.1,
                rot_noise: float = 1e-2, rot_vel_noise: float = 0.1):
        """
        【预测步】接入外部时钟 dt，维持噪声维度的解耦控制。
        """
        self.system_delay = dt

        # 动态重构状态转移矩阵 F
        self.F.fill(0)
        for i in range(6):
            base = i * 2
            self.F[base, base] = 1.0
            self.F[base, base + 1] = dt
            self.F[base + 1, base + 1] = 1.0

        # 对齐 3D 版本的解耦过程噪声 Q (对角线近似，保持调参体感一致)
        self.Q.fill(0)
        
        qp_xy = (pos_noise_xy**2) * (dt**3) / 3.0
        q_cov_xy = (pos_noise_xy**2) * (dt**2) / 2.0
        qv_xy = (vel_noise_xy**2) * dt

        qp_z = (pos_noise_z**2) * (dt**3) / 3.0
        q_cov_z = (pos_noise_z**2) * (dt**2) / 2.0
        qv_z = (vel_noise_z**2) * dt

        qr = (rot_noise * dt) ** 2
        qvr = (rot_vel_noise * dt) ** 2

        self.Q[0,0] = qp_xy; self.Q[1,1] = qv_xy; self.Q[0,1] = q_cov_xy; self.Q[1,0] = q_cov_xy
        self.Q[2,2] = qp_xy; self.Q[3,3] = qv_xy; self.Q[2,3] = q_cov_xy; self.Q[3,2] = q_cov_xy
        self.Q[4,4] = qp_z;  self.Q[5,5] = qv_z;  self.Q[4,5] = q_cov_z;  self.Q[5,4] = q_cov_z
        
        for i in range(3):
            idx = 6 + i * 2
            self.Q[idx, idx] = qr
            self.Q[idx+1, idx+1] = qvr

        _fast_ekf_predict(self.X, self.P, self.F, self.Q)

    def update(self, z_pos: np.ndarray, z_quat: np.ndarray,
               meas_noise_xy: float = 5e-3, meas_noise_z: float = 1e-2,
               meas_noise_rot: float = 1e-2):
        """
        【观测步】接收外部四元数并解算，融合当前状态。
        """
        self.frame_count += 1

        # 四元数转欧拉角进入观测向量 Z
        z_euler = self.quat_to_euler(z_quat)
        Z = np.array([z_pos[0], z_pos[1], z_pos[2], z_euler[0], z_euler[1], z_euler[2]], dtype=np.float64)

        # 解耦观测噪声 R
        self.R.fill(0)
        self.R[0,0] = self.R[1,1] = meas_noise_xy ** 2
        self.R[2,2] = meas_noise_z ** 2
        self.R[3,3] = self.R[4,4] = self.R[5,5] = meas_noise_rot ** 2

        # 计算残差 Y
        Y = Z - self.H @ self.X
        
        # 欧拉角边界修正：确保旋转误差映射到 [-pi, pi] 之间，防止突跳
        for i in range(3, 6):
            while Y[i] > np.pi:
                Y[i] -= 2.0 * np.pi
            while Y[i] < -np.pi:
                Y[i] += 2.0 * np.pi

        _fast_ekf_update_inplace(self.X, self.P, self.H, self.R, Y, self.I)

    def get_future_pose(self) -> tuple[np.ndarray, np.ndarray]:
        """
        【前馈预测】平移使用匀速前馈，姿态透传滤波值（降级以保持稳定性），最终返回四元数。
        """
        # 获取当前的滤波平滑位置和欧拉角
        cur_pos = np.array([self.X[0], self.X[2], self.X[4]], dtype=np.float64)
        cur_euler = np.array([self.X[6], self.X[8], self.X[10]], dtype=np.float64)
        
        # 实时转换回四元数，准备作为保底或最终输出
        cur_quat = self.euler_to_quat(cur_euler)

        # 1. 状态机拦截：DETECTING 阶段直接返回平滑值
        if self.frame_count < self.DETECTING_THRESHOLD:
            return cur_pos, cur_quat

        # 2. 计算时间提前量
        if self.predict_mode == "manual":
            t = self.manual_predict_time
        elif self.predict_mode == "auto":
            t = self.system_delay
        elif self.predict_mode == "hybrid":
            t = self.manual_predict_time + self.system_delay
        else:
            t = 0.0

        if t == 0.0:
            return cur_pos, cur_quat

        # 3. 对位移进行匀速前馈补偿 (X[1], X[3], X[5] 分别对应 vx, vy, vz)
        pred_x = self.X[0] + self.X[1] * t
        pred_y = self.X[2] + self.X[3] * t
        pred_z = self.X[4] + self.X[5] * t
        pos_future = np.array([pred_x, pred_y, pred_z], dtype=np.float64)

        # 姿态默认保持当前最新滤波值（不叠加旋转前馈，避免欧拉角万向锁和超调导致的机械臂剧烈扭动）
        return pos_future, cur_quat

    def set_predict_mode(self, mode: str, manual_time: float = None):
        if mode in ["manual", "auto", "hybrid", "none"]:
            self.predict_mode = mode
        if manual_time is not None:
            self.manual_predict_time = manual_time

    # ── 静态姿态转换工具 ─────────────────────────────────────────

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
        cy = np.cos(yaw * 0.5)
        sy = np.sin(yaw * 0.5)
        cp = np.cos(pitch * 0.5)
        sp = np.sin(pitch * 0.5)
        cr = np.cos(roll * 0.5)
        sr = np.sin(roll * 0.5)

        w = cr * cp * cy + sr * sp * sy
        x = sr * cp * cy - cr * sp * sy
        y = cr * sp * cy + sr * cp * sy
        z = cr * cp * sy - sr * sp * cy

        return np.array([x, y, z, w], dtype=np.float64)