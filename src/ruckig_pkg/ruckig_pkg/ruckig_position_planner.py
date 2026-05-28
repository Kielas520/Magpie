import time
import queue
import threading

import numpy as np
import ruckig
from ruckig import InputParameter, OutputParameter, Trajectory, Ruckig, Result


class TrajectoryWrapper3D:
    """仅用于 3 自由度 (x, y, z) 的轨迹封装"""

    def __init__(self, trajectory, dof: int = 3):
        self._trajectory = trajectory
        self._dof = dof

    @property
    def duration(self) -> float:
        if self._trajectory is None:
            return 0.0
        return self._trajectory.duration

    def at_time(self, t: float):
        if self._trajectory is None:
            return None
        if t < 0.0:
            t = 0.0
        if t > self.duration:
            t = self.duration
        return self._trajectory.at_time(t)

    def _get_raw_trajectory(self):
        return self._trajectory


class RuckigPositionPlanner:
    """
    仅对 3 维笛卡尔位置 (x, y, z) 做在线 Ruckig 规划的 Planner。

    - 内部 Ruckig 对象 dof=3
    - 不处理姿态，不做角度解包
    - pose_callback 仅需返回 [x, y, z] 或 None
    """

    def __init__(
        self,
        control_period: float = 0.01,
        max_velocity=None,
        max_acceleration=None,
        max_jerk=None,
    ):
        self.dof = 3
        self.dt = control_period

        if max_velocity is None:
            max_velocity = [0.1] * self.dof
        if max_acceleration is None:
            max_acceleration = [0.08] * self.dof
        if max_jerk is None:
            max_jerk = [0.02] * self.dof

        self.max_velocity = np.array(max_velocity[: self.dof])
        self.max_acceleration = np.array(max_acceleration[: self.dof])
        self.max_jerk = np.array(max_jerk[: self.dof])

        self.ruckig = Ruckig(self.dof, self.dt)
        self.input_param = InputParameter(self.dof)
        self.output_param = OutputParameter(self.dof)

        self.input_param.max_velocity = self.max_velocity.tolist()
        self.input_param.max_acceleration = self.max_acceleration.tolist()
        self.input_param.max_jerk = self.max_jerk.tolist()

        # 初始状态
        self.input_param.current_position = [0.0] * self.dof
        self.input_param.current_velocity = [0.0] * self.dof
        self.input_param.current_acceleration = [0.0] * self.dof
        self.input_param.target_position = [0.0] * self.dof
        self.input_param.target_velocity = [0.0] * self.dof
        self.input_param.target_acceleration = [0.0] * self.dof

        self.stop_event = threading.Event()
        self.thread = None
        self.robot_state_set = False
        self.state_lock = threading.Lock()

        # 位置收敛阈值（仅位置）
        self.position_convergence_threshold = 1e-3

        # 仅在收到目标后迭代；到达 Finished 后停止，等待新目标
        self._motion_active = False

    # ================= 基本接口 =================

    def set_initial_current(self, current_pos, current_vel=None, current_acc=None):
        """设置初始位置 (只需 xyz)"""
        current_pos = np.array(current_pos, dtype=float).flatten()[: self.dof]
        with self.state_lock:
            self.input_param.current_position = current_pos.tolist()
            self.input_param.target_position = current_pos.tolist()

            if current_vel is not None:
                v = np.array(current_vel, dtype=float).flatten()[: self.dof]
                self.input_param.current_velocity = v.tolist()
            else:
                self.input_param.current_velocity = [0.0] * self.dof

            if current_acc is not None:
                a = np.array(current_acc, dtype=float).flatten()[: self.dof]
                self.input_param.current_acceleration = a.tolist()
            else:
                self.input_param.current_acceleration = [0.0] * self.dof

        self.robot_state_set = True
        # 重新初始化时认为当前没有进行中的运动，等待新目标触发
        if hasattr(self, "_motion_active"):
            self._motion_active = False
        print(f"[RuckigPositionPlanner] 初始位置已设置: {current_pos}", flush=True)

    def update_current_state(self, current_pos, current_vel=None, current_acc=None):
        """
        位置反馈接口（可选）。
        默认不直接覆盖 Ruckig 内部状态，以避免引入突变；
        如果你完全信任外部位置，可以在这里实现同步逻辑。
        """
        # 当前实现保持空实现，与 6D 版本一致地避免误用
        return

    def start(self, param_queue, servo_queue=None, pose_callback=None):
        """
        启动在线规划线程。

        参数:
          - param_queue: 输入目标队列，元素为 [x, y, z]
          - servo_queue: 输出轨迹队列（可选），元素为 {'position': ..., 'velocity': ..., 'acceleration': ...}
          - pose_callback: 获取实际 xyz 位置的回调，返回 [x, y, z] 或 None
        """
        if self.thread and self.thread.is_alive():
            return
        self.stop_event.clear()
        self.pose_callback = pose_callback
        self.thread = threading.Thread(
            target=self.run_loop, args=(param_queue, servo_queue), daemon=True
        )
        self.thread.start()

    def end(self):
        self.stop_event.set()
        if self.thread:
            self.thread.join()

    # ================= 线程循环 =================

    def run_loop(self, param_queue, servo_queue):
        print(f"[RuckigPositionPlanner] 线程启动, dt={self.dt}", flush=True)

        while not self.stop_event.is_set():
            loop_start = time.time()

            if not self.robot_state_set:
                time.sleep(0.1)
                continue

            # 1. 处理新目标（只取最新的 xyz）
            try:
                new_target = None
                while not param_queue.empty():
                    new_target = param_queue.get_nowait()

                if new_target is not None:
                    with self.state_lock:
                        curr_pos = np.array(self.input_param.current_position)
                        tgt_pos = np.array(new_target, dtype=float).flatten()[: self.dof]

                        pos_diff = np.linalg.norm(tgt_pos - curr_pos)
                        print(
                            "[RuckigPosition] 收到新目标点:\n"
                            f"  当前 xyz: {curr_pos}\n"
                            f"  目标 xyz: {tgt_pos}\n"
                            f"  位置距离: {pos_diff:.4f}m",
                            flush=True,
                        )

                        self.input_param.target_position = tgt_pos.tolist()
                        self._motion_active = True

                        # 恢复运动学限制
                        self.input_param.max_velocity = self.max_velocity.tolist()
                        self.input_param.max_acceleration = (
                            self.max_acceleration.tolist()
                        )
                        self.input_param.max_jerk = self.max_jerk.tolist()
            except Exception as e:
                print(f"[RuckigPosition] 队列处理错误: {e}", flush=True)

            # 没有正在进行的运动时，不做 update，等待新目标
            if not self._motion_active:
                elapsed = time.time() - loop_start
                if elapsed < self.dt:
                    time.sleep(self.dt - elapsed)
                continue

            # 2. 运行 Ruckig
            res = self.ruckig.update(self.input_param, self.output_param)

            if res in (Result.Working, Result.Finished):
                new_pos = self.output_param.new_position
                new_vel = self.output_param.new_velocity
                new_acc = self.output_param.new_acceleration

                # 将结果写回作为下一步输入
                self.input_param.current_position = new_pos
                self.input_param.current_velocity = new_vel
                self.input_param.current_acceleration = new_acc

                if servo_queue is not None:
                    try:
                        servo_queue.put_nowait(
                            {
                                "position": new_pos,
                                "velocity": new_vel,
                                "acceleration": new_acc,
                            }
                        )
                    except queue.Full:
                        try:
                            servo_queue.get_nowait()
                            servo_queue.put_nowait(
                                {
                                    "position": new_pos,
                                    "velocity": new_vel,
                                    "acceleration": new_acc,
                                }
                            )
                        except queue.Empty:
                            pass
            else:
                print(f"[RuckigPosition] 计算错误代码: {res}", flush=True)

            # 3. 规划完成后停止迭代，等待下一次新目标
            if res == Result.Finished:
                self._motion_active = False

            # 4. 保持循环周期
            elapsed = time.time() - loop_start
            if elapsed < self.dt:
                time.sleep(self.dt - elapsed)

