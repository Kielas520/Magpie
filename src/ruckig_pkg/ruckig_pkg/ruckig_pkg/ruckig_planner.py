import time
import queue
import threading
import numpy as np
from ruckig import InputParameter, OutputParameter, Trajectory, Ruckig, Result


class TrajectoryWrapper:
    """
    轨迹包装类（算法层内部使用）
    封装 Ruckig Trajectory 对象，提供统一的访问接口
    """
    def __init__(self, trajectory, dof):
        """
        参数:
            trajectory: Ruckig Trajectory 对象
            dof: 自由度
        """
        self._trajectory = trajectory
        self._dof = dof
    
    @property
    def duration(self):
        """获取轨迹持续时间"""
        if self._trajectory is None:
            return 0.0
        return self._trajectory.duration
    
    def at_time(self, time):
        """
        获取指定时刻的状态
        
        参数:
            time: 时间（秒）
        
        返回:
            tuple: (position, velocity, acceleration)
        """
        if self._trajectory is None:
            return None
        if time < 0:
            time = 0.0
        if time > self.duration:
            time = self.duration
        return self._trajectory.at_time(time)
    
    def _get_raw_trajectory(self):
        """获取原始轨迹对象（仅用于算法层内部）"""
        return self._trajectory


class RuckigPlanner:
    def __init__(self, dof=6, control_period=0.01, max_velocity=None, max_acceleration=None, max_jerk=None):
        self.dof = dof
        self.dt = control_period
        # 位置收敛阈值（米）：小于该阈值则认为已经到达目标，不再触发重新规划
        self.position_convergence_threshold = 1e-3
        # 姿态收敛阈值（弧度）：目前暂不使用，如有需要可一并判断
        self.orientation_convergence_threshold = 1e-3

        # 默认参数设置
        if max_velocity is None: max_velocity = [0.1]*dof
        if max_acceleration is None: max_acceleration = [0.08]*dof
        if max_jerk is None: max_jerk = [0.02]*dof

        self.max_velocity = np.array(max_velocity)
        self.max_acceleration = np.array(max_acceleration)
        self.max_jerk = np.array(max_jerk)

        self.ruckig = Ruckig(self.dof, self.dt)
        self.input_param = InputParameter(self.dof)
        self.output_param = OutputParameter(self.dof)
        
        # 将参数转为 list 传给 Ruckig
        self.input_param.max_velocity = self.max_velocity.tolist()
        self.input_param.max_acceleration = self.max_acceleration.tolist()
        self.input_param.max_jerk = self.max_jerk.tolist()

        # 初始状态占位
        self.input_param.current_position = [0.0] * dof
        self.input_param.current_velocity = [0.0] * dof
        self.input_param.current_acceleration = [0.0] * dof
        self.input_param.target_position = [0.0] * dof
        self.input_param.target_velocity = [0.0] * dof
        self.input_param.target_acceleration = [0.0] * dof

        self.stop_event = threading.Event()
        self.thread = None
        self.robot_state_set = False
        self.state_lock = threading.Lock()

    def set_initial_current(self, current_pos, current_vel=None, current_acc=None):
        with self.state_lock:
            # 确保转换为 list
            self.input_param.current_position = list(current_pos)
            self.input_param.target_position = list(current_pos) # 初始目标=当前位置
            
            if current_vel is not None:
                self.input_param.current_velocity = list(current_vel)
            else:
                self.input_param.current_velocity = [0.0] * self.dof
                
            if current_acc is not None:
                self.input_param.current_acceleration = list(current_acc)
            else:
                self.input_param.current_acceleration = [0.0] * self.dof
                
        self.robot_state_set = True
        print(f"[RuckigPlanner] 初始状态已设置: {current_pos[:3]}", flush=True)


    def start(self, param_queue, servo_queue=None, pose_callback=None):
        """
        启动Ruckig规划器线程
        
        参数:
            param_queue: 目标位姿输入队列
            servo_queue: 轨迹输出队列
            pose_callback: 获取实际位姿的回调函数，返回 [x, y, z, rx, ry, rz] 或 None
        """
        if self.thread and self.thread.is_alive(): return
        self.stop_event.clear()
        self.pose_callback = pose_callback  # 存储回调函数
        self.thread = threading.Thread(target=self.run_loop, args=(param_queue, servo_queue), daemon=True)
        self.thread.start()

    ## 线程运行循环

    def run_loop(self, param_queue, servo_queue):
        print(f"[RuckigPlanner] 线程启动, dt={self.dt}", flush=True)
        
        while not self.stop_event.is_set():
            loop_start = time.time()
            
            if not self.robot_state_set:
                time.sleep(0.1)
                continue

            # 1. 处理新目标
            try:
                # 获取队列中最新的目标（如果积压了多个，只取最后一个）
                new_target = None
                while not param_queue.empty():
                    new_target = param_queue.get_nowait()

                #获取到最新的目标点之后，进行处理

                if new_target is not None:

                    with self.state_lock:
                        #注意这里的获取当前位置并不是机械臂的实际位置，而是上一次ruckig计算的输出位置
                        curr_pos = np.array(self.input_param.current_position)
                        tgt_pos = np.array(new_target)
                        
                        # 调试：记录目标点信息（位置 + 姿态），统一保留三位小数
                        pos_diff = np.linalg.norm(tgt_pos[:3] - curr_pos[:3])
                        curr_str = np.array2string(
                            curr_pos, formatter={"float_kind": lambda x: f"{x:.3f}"}
                        )
                        tgt_str = np.array2string(
                            tgt_pos, formatter={"float_kind": lambda x: f"{x:.3f}"}
                        )
                        print(
                            "[Ruckig] 收到新目标点:\n"
                            f"  当前位置(含姿态): {curr_str}\n"
                            f"  目标位置(含姿态): {tgt_str}\n"
                            f"  末端位置距离: {pos_diff:.3f}m",
                            flush=True,
                        )
                        
                        # --- 关键修复：最短路径解包 (Shortest Path Unwrapping) ---
                        # 仅修改目标点，绝不修改当前点
                        # 前3位是XYZ，后3位是RPY
                        
                        # 对 RPY (索引 3, 4, 5) 进行处理
                        for i in range(3, 6):
                            diff = tgt_pos[i] - curr_pos[i]
                            # 将差值限制在 [-pi, pi] 之间，然后加回当前位置
                            # 这样可以保留圈数信息 (例如从 359度 -> 1度，变成 359 -> 361)
                            diff_wrapped = (diff + np.pi) % (2 * np.pi) - np.pi
                            tgt_pos[i] = curr_pos[i] + diff_wrapped
                        
                        self.input_param.target_position = tgt_pos.tolist()
                        # 目标位置设置后的完整位姿打印（含姿态），三位小数
                        tgt_unwrapped_str = np.array2string(
                            tgt_pos, formatter={"float_kind": lambda x: f"{x:.3f}"}
                        )
                        print(
                            "[Ruckig] 设置目标位姿(含姿态): "
                            f"{tgt_unwrapped_str}",
                            flush=True,
                        )
                        
                        # 重置运动学限制（如果之前为了停止而设为0）
                        self.input_param.max_velocity = self.max_velocity.tolist()
                        self.input_param.max_acceleration = self.max_acceleration.tolist()

            except Exception as e:
                print(f"[Ruckig] 队列处理错误: {e}")

            # 2. 执行 Ruckig 计算
            res = self.ruckig.update(self.input_param, self.output_param)
            

            if res == Result.Working or res == Result.Finished:
                new_pos = self.output_param.new_position
                new_vel = self.output_param.new_velocity
                new_acc = self.output_param.new_acceleration
                
                # # 调试：记录状态（降低频率）
                # if not hasattr(self, '_debug_counter'):
                #     self._debug_counter = 0
                # self._debug_counter += 1
                
                # if self._debug_counter % 100 == 0:  # 每100次循环记录一次
                #     max_vel = max([abs(v) for v in new_vel])
                #     print(f"[Ruckig] 状态: {res}, 位置: {new_pos[:3]}, 速度: {new_vel[:3]}, 最大速度: {max_vel:.6f}", flush=True)
                
                # 更新 Ruckig 内部状态为下一时刻的输入
                self.input_param.current_position = new_pos
                self.input_param.current_velocity = new_vel
                self.input_param.current_acceleration = new_acc
                
                # 发送结果
                if servo_queue:
                    # 持续发送，即使速度为0也要发送（防止Servo超时）
                    try:
                        servo_queue.put_nowait({
                            'position': new_pos,
                            'velocity': new_vel,
                            'acceleration': new_acc
                        })
                    except queue.Full:
                        # 队列满时，丢弃最旧的数据
                        try:
                            servo_queue.get_nowait()
                            servo_queue.put_nowait({
                                'position': new_pos,
                                'velocity': new_vel,
                                'acceleration': new_acc
                            })
                        except queue.Empty:
                            pass
            else:
                print(f"[Ruckig] 计算错误代码: {res}", flush=True)
            # 3. 维持周期
            elapsed = time.time() - loop_start
            if elapsed < self.dt:
                time.sleep(self.dt - elapsed)

    def end(self):
        self.stop_event.set()
        if self.thread: self.thread.join()

