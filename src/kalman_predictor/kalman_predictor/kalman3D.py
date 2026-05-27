"""
Kalman3D: 6 维恒定速度 Kalman 滤波器 [x, y, z, vx, vy, vz]。

专为物流抓取场景设计，核心功能：
1. 状态估计：融合带有延迟的观测位姿。
2. 前馈预测：根据预测模式 (manual/auto/hybrid) 计算物体在未来的位置，补偿系统延时。
3. 状态机机制：引入 DETECTING 预热期，防止初始速度未收敛导致预测乱飞。

纯矩阵运算，零 ROS/OpenCV 依赖。
"""

import numpy as np

class Kalman3D:
    def __init__(self, init_x: float, init_y: float, init_z: float,
                 predict_mode: str = "hybrid", 
                 manual_predict_time: float = 0.1):
        """
        Args:
            init_x, init_y, init_z: 初始观测坐标 (通常是 base_link 下的 m)
            predict_mode: 预测模式 "manual"|"auto"|"hybrid"|"none"
            manual_predict_time: 手动预测时间 (秒)
        """
        # ── 状态与预测配置 ─────────────────────────────────────
        self.predict_mode = predict_mode
        self.manual_predict_time = manual_predict_time
        
        # 记录真实的系统更新周期 (秒)
        self.system_delay = 0.0
        # 记录最后一次真实的观测值
        self.last_raw_z = np.array([init_x, init_y, init_z], dtype=np.float64)

        # ── 状态机相关 ─────────────────────────────────────────
        self.frame_count = 1  # 初始化即算作第 1 帧观测
        self.DETECTING_THRESHOLD = 10  # 满 10 帧进入 TRACKING 状态

        # ── 卡尔曼状态 x(6): [x, y, z, vx, vy, vz] ──────────
        self.x = np.array([init_x, init_y, init_z,
                           0.0, 0.0, 0.0], dtype=np.float64)

        # ── 初始协方差 P ─────────────────────────────────────
        self.P = np.diag([0.1, 0.1, 0.01,   # 位置不确定性
                          1.0, 1.0, 1.0])   # 速度不确定性

        # ── 测量矩阵 H ───────────────────────────────────────
        self.H = np.array([[1, 0, 0, 0, 0, 0],
                           [0, 1, 0, 0, 0, 0],
                           [0, 0, 1, 0, 0, 0]], dtype=np.float64)

        self.I = np.eye(6, dtype=np.float64)

    def predict(self, dt: float, 
                pos_noise_xy: float = 1e-3, pos_noise_z: float = 1e-3,
                vel_noise_xy: float = 0.1, vel_noise_z: float = 0.1):
        """
        【状态更新 - 预测步】时间推移 dt 秒，更新内部状态。
        """
        self.system_delay = dt

        F = np.array([[1, 0, 0, dt, 0,  0],
                      [0, 1, 0, 0,  dt, 0],
                      [0, 0, 1, 0,  0,  dt],
                      [0, 0, 0, 1,  0,  0],
                      [0, 0, 0, 0,  1,  0],
                      [0, 0, 0, 0,  0,  1]], dtype=np.float64)

        # 分离 XY 和 Z 轴的过程噪声
        qp_xy = (pos_noise_xy * dt) ** 2
        qp_z = (pos_noise_z * dt) ** 2
        qv_xy = (vel_noise_xy * dt) ** 2
        qv_z = (vel_noise_z * dt) ** 2
        
        Q = np.diag([qp_xy, qp_xy, qp_z, qv_xy, qv_xy, qv_z])  

        self.x = F @ self.x
        self.P = F @ self.P @ F.T + Q

    def update(self, z: np.ndarray, 
               meas_noise_xy: float = 5e-3, meas_noise_z: float = 1e-2):
        """
        【状态更新 - 观测步】用最新传感器数据校准当前状态。
        """
        self.last_raw_z = z.copy()
        
        self.frame_count += 1

        y = z - self.H @ self.x
        
        # 构造分离的观测噪声矩阵 R
        R = np.diag([meas_noise_xy**2, meas_noise_xy**2, meas_noise_z**2])
        S = self.H @ self.P @ self.H.T + R
        
        K = self.P @ self.H.T @ np.linalg.inv(S)

        self.x = self.x + K @ y
        self.P = (self.I - K @ self.H) @ self.P

    def get_future_pose(self) -> np.ndarray:
        """
        【前馈预测】根据当前状态机与预测档位，计算物体在未来的三维坐标。
        
        Returns:
            np.ndarray: 输出位置 [x, y, z]
        """
        # 1. 状态机拦截：DETECTING 阶段拦截前馈预测
        if self.frame_count < self.DETECTING_THRESHOLD:
            # 速度未收敛，强制透传当前滤波平滑位置，不叠加时间变量
            return self.x[0:3].copy()

        # 2. 处于 TRACKING 或 TMP_LOST 状态，计算时间提前量
        if self.predict_mode == "manual":
            t = self.manual_predict_time
        elif self.predict_mode == "auto":
            t = self.system_delay
        elif self.predict_mode == "hybrid":
            t = self.manual_predict_time + self.system_delay
        else:
            t = 0.0

        # 3. 0 预测时间时，直接回退到传感器原始观测
        if t == 0.0:
            return self.x[0:3].copy() # 替换掉 return self.last_raw_z

        # 4. 匀速直线运动前馈推算: pos_future = pos_now + vel_now * t
        pos_now = self.x[0:3]
        vel_now = self.x[3:6]
        
        pos_future = pos_now + vel_now * t
        return pos_future

    def set_predict_mode(self, mode: str, manual_time: float = None):
        """动态修改预测档位"""
        if mode in ["manual", "auto", "hybrid", "none"]:
            self.predict_mode = mode
        if manual_time is not None:
            self.manual_predict_time = manual_time