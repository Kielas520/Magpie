import time
import random
import queue
import threading

import numpy as np
import ruckig
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D
from Step_output.realEnv.realRobots.universalRobotics.ur5RobotAgent import ur5RobotAgent
from Step_upper_schedule.SoundPlanner.utils.trans_utils import axis_angle_to_rpy, rpy_to_axis_angle


class RuckigCartesianThread:
    """
    线程中运行Ruckig插值。
    - 首次启动时：设置一次“当前状态”
    - 随时可往 param_queue 放“新的目标末端姿态 target_pos”
    - Ruckig 会保持速度/加速度的连续性，自动平滑到新目标`
    """

    def __init__(self,
                 dof=6,               # 6维: [x,y,z,rx,ry,rz]，用轴角表示
                 control_period=0.008, # 插值周期
                 max_velocity=None,
                 max_acceleration=None,
                 max_jerk=None):
        self.dof = dof
        self.dt = control_period

        # Ruckig核心对象
        self.ruckig = ruckig.Ruckig(self.dof, self.dt)
        self.input_param = ruckig.InputParameter(self.dof)
        self.output_param = ruckig.OutputParameter(self.dof)

        if max_velocity is None:
            max_velocity = [0.5, 0.5, 0.5, 0.5, 0.5, 0.5]
        if max_acceleration is None:
            max_acceleration = [5.0, 5.0, 5.0, 5.0, 5.0, 5.0]
        if max_jerk is None:
            max_jerk = [5, 5, 5, 5, 5, 5]    # 加速度的一阶导数

        self.input_param.max_velocity = max_velocity
        self.input_param.max_acceleration = max_acceleration
        self.input_param.max_jerk = max_jerk

        # 初始状态(只在一开始设置一次)
        self.input_param.current_position = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        self.input_param.current_velocity = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        self.input_param.current_acceleration = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]

        # 目标状态(后面会频繁更新)
        self.input_param.target_position = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        self.input_param.target_velocity = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        self.input_param.target_acceleration = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]

        # 线程控制
        self.stop_event = threading.Event()
        self.thread = None

        # 是否已经设置过“初始current”的标志
        self.initialized = False

    def start(self, param_queue, servo_queue=None):
        """
        :param param_queue: 用户只往里put "新的目标姿态"即可(仅target)。
                           也可以把初始姿态一起塞进某条指令，但只做一次即可。
        :param servo_queue: 如果需要把插值结果发给其他线程，可传这个队列
        """
        if self.thread and self.thread.is_alive():
            print("[RuckigCartesianThread] 线程已在运行，无需重复start")
            return

        self.stop_event.clear()
        self.thread = threading.Thread(
            target=self._run_loop,
            args=(param_queue, servo_queue),
            daemon=True
        )
        self.thread.start()
        print("[RuckigCartesianThread] 启动线程...")

    def end(self):
        print("[RuckigCartesianThread] 请求停止")
        self.stop_event.set()
        if self.thread:
            self.thread.join()
        print("[RuckigCartesianThread] 线程已结束.")

    def set_initial_current(self, current_pos, current_vel=None, current_acc=None):
        """
        在启动之前(或刚启动时)，设置一次初始姿态，传入的是完整位姿，用米和轴角表示
        只设置一次，让Ruckig从这里开始记录速度/加速度。
        """
        self.input_param.current_position = current_pos
        self.input_param.target_position = current_pos
        if current_vel is not None:
            self.input_param.current_velocity = current_vel
            self.input_param.target_velocity = current_vel
        if current_acc is not None:
            self.input_param.current_acceleration = current_acc
            self.input_param.target_acceleration = current_acc
        self.initialized = True
        print("[RuckigCartesianThread] 已设置初始 current_state=", current_pos)

    def _run_loop(self, param_queue, servo_queue):
        """
        后台插值循环:
        1) 若 param_queue 有新目标 => 更新 target_position
        2) ruckig.update() => 得到 new_pos => 放入 servo_queue
        """
        print("[RuckigCartesianThread] 线程运行中, 周期=%.4fs" % self.dt)
        while not self.stop_event.is_set():
            t0 = time.time()

            # 如果还没有设置过 initial current，就一直等
            if not self.initialized:
                time.sleep(self.dt)
                continue

            # 检查 param_queue 里是否有 "新的目标"
            try:
                while True:
                    new_target = param_queue.get_nowait()
                    # 转成rpy再规划，这里的rpy必定为正数
                    rpy = axis_angle_to_rpy(new_target[3:])

                    # print("目标位置转化为rpy为:",rpy)
                    # print("归一化后的当前位置rpy为:",self.input_param.current_position)

                    # 为了防止转360度，要把rpy变为一个离当前角度最近的角度
                    for i in range(len(rpy)):
                        if rpy[i] - self.input_param.current_position[i + 3] > np.pi:
                            rpy[i] = rpy[i] - 2*np.pi
                        elif rpy[i] - self.input_param.current_position[i + 3] < -np.pi:
                            rpy[i] = rpy[i] + 2*np.pi
                    # z轴180度是等同的
                    # 不对，这里的z轴是机械臂坐标下的，不是基坐标下的

                    # print("最终需要移动到的rpy为:",rpy)
                    
                    # 如果你的消息结构里只有 "target_pos"，
                    # 那么new_target就是一个6维列表
                    self.input_param.target_position = new_target[:3] + rpy
            except queue.Empty:
                # 更新当前位置，全部归1化！
                for i in range(3):
                    if self.input_param.current_position[i + 3] < 0:
                        self.input_param.current_position[i + 3] += 2*np.pi
                    if self.input_param.current_position[i + 3] > 2*np.pi:
                        self.input_param.current_position[i + 3] -= 2*np.pi
                pass

            # 调用 Ruckig
            res = self.ruckig.update(self.input_param, self.output_param)
            if res == ruckig.Result.Error:
                print("[_run_loop] Ruckig插值出错!")
            else:
                # 取出新的 pos/vel
                new_pos = list(self.output_param.new_position)
                new_vel = list(self.output_param.new_velocity)
                new_acc = list(self.output_param.new_acceleration)

                # Ruckig自己维护 current
                self.input_param.current_position = new_pos
                self.input_param.current_velocity = new_vel
                self.input_param.current_acceleration = new_acc

                # 如果需要给外部消费，可放进 servo_queue
                if servo_queue:
                    # 外部消费的时候转成轴角
                    r = rpy_to_axis_angle(new_pos[3:])
                    # print("目标rpy：", new_pos)
                    # print("目标轴角：", new_pos[:3] + r)
                    # print("target position via ruckig:",new_pos[:3] + r)
                    servo_queue.put(new_pos[:3] + r)
                # print("[_run_loop] 输出的下一步机器人末端位置=", new_pos)

            # 维持固定周期
            elapsed = time.time() - t0
            remain = self.dt - elapsed
            if remain > 0:
                time.sleep(remain)

            # print("单次装入位姿所消耗的时间： ", time.time() - t0)

        print("[RuckigCartesianThread] 线程退出循环.")

    def run_visualization(self,
                          param_queue,
                          servo_queue,
                          xyz_range=([[-0.2, 0.2], [-0.2, 0.2], [0.1, 0.3]]),
                          init_xyz=[0.0, 0.0, 0.1, 0.0, 0.0, 0.0],
                          target_update_interval=1.0,
                          total_time=10.0):
        """
        在此函数里:
          1. 设置初始位置
          2. start() 启动插值线程
          3. 启动一个线程, 每隔 target_update_interval秒 产生随机目标 => param_queue
          4. 用matplotlib 3D 动态展示 servo_queue 中的新点
          5. 结束后 end() 停止插值线程

        :param xyz_range: 3个坐标的范围, 如 [ [-0.2,0.2], [-0.2,0.2], [0.1,0.3] ]
        :param init_xyz: 初始 [x,y,z]
        :param target_update_interval: 随机目标更新间隔(秒)
        :param total_time: 演示持续时间(秒)
        """
        # (1) 设置初始位置
        initial_pose = init_xyz + [0.0, 0.0, 0.0]
        self.set_initial_current(initial_pose)

        # (2) 启动插值线程
        self.start(param_queue, servo_queue)

        # (3) 启动随机目标生产线程
        stop_gen_event = threading.Event()

        last_get_time = None

        def gen_random_target():
            while not stop_gen_event.is_set():
                x = random.uniform(*xyz_range[0])
                y = random.uniform(*xyz_range[1])
                z = random.uniform(*xyz_range[2])
                # param_queue.put([x, y, z, 0.0, 0.0, 0.0])  # 放入目标队列
                time.sleep(target_update_interval)

        gen_thread = threading.Thread(target=gen_random_target, daemon=True)
        gen_thread.start()

        # (4) matplotlib 3D 动态可视化
        plt.ion()
        fig = plt.figure()
        ax = fig.add_subplot(111, projection='3d')

        # 设置坐标范围
        ax.set_xlim([-1, 1])
        ax.set_ylim([-1, 1])
        ax.set_zlim([0, 1.2])
        ax.set_xlabel('X (m)')
        ax.set_ylabel('Y (m)')
        ax.set_zlabel('Z (m)')
        ax.set_title('Ruckig 3D Visualization')

        # 维护三条列表, 用于存放轨迹上的所有点
        x_data = [init_xyz[0]]
        y_data = [init_xyz[1]]
        z_data = [init_xyz[2]]

        # 用一条线(line)来表示轨迹
        # 'r-' 表示红色实线, 也可以改成 'bo-' (蓝色小圆圈连线)等
        line, = ax.plot(x_data, y_data, z_data, 'r-', label='Trajectory')

        start_time = time.time()
        last_draw = time.time()

        while True:
            if time.time() - start_time > total_time:
                break

            # 从 servo_queue 尝试读取最新位置
            new_point = None
            try:
                new_point = servo_queue.get_nowait()[:3]    # [x, y, z]
            except queue.Empty:
                pass

            # 如果有新的点, 将其加入轨迹
            if new_point is not None:

                now = time.time()
                if last_get_time is None:
                    last_get_time = now
                else:
                    time_delta = now - last_get_time
                    # print(f"[consumer_thread] interval={time_delta:.4f}s, new_pos={new_point}")
                    last_get_time = now

                x_data.append(new_point[0])
                y_data.append(new_point[1])
                z_data.append(new_point[2])

                # 更新 line 数据
                line.set_xdata(x_data)
                line.set_ydata(y_data)
                line.set_3d_properties(z_data)

            # 适度控制刷新频率
            if (time.time() - last_draw) > 0.02:
                plt.draw()
                plt.pause(0.001)
                last_draw = time.time()

            # time.sleep(0.01)

        # 退出前, 停止生成随机目标
        stop_gen_event.set()
        gen_thread.join()

        # 停止插值线程
        self.end()

        plt.ioff()
        plt.show()
        print("[run_visualization] 演示结束.")


    def run_robot_demo(self,
                       param_queue,
                       servo_queue,
                       robot,
                       xyz_range=([[-0.2, 0.2], [-0.2, 0.2], [0.1, 0.3]]),
                       init_pose=[0, 0, 0.1, 0, 0, 0],  # 6维 [x,y,z,rx,ry,rz]
                       target_update_interval=1.0,
                       total_time=30.0):
        """
        真实机械臂演示：让Ruckig生成插值点后，通过rtde_c控制机械臂。

        :param param_queue: 生产目标点的队列 (6维 [x,y,z,rx,ry,rz])
        :param servo_queue: Ruckig插值的输出队列
        :param rtde_c: 机械臂的控制对象, 例如 UR 的 RTDEControlInterface 实例
        :param xyz_range: 在此范围内随机生成 [x,y,z]；旋转可视你需要一并随机
        :param init_xyz: 机械臂初始末端姿态(笛卡尔+Rodrigues旋转)
        :param target_update_interval: 每隔多少秒往param_queue放新目标
        :param total_time: 运行时长
        """

        # 1) 设置机械臂初始位置(若需要先moveL到init_xyz)
        print("[run_robot_demo] Move to init position:", init_pose)
        try:
            robot.moveL(init_pose, 0.2, 0.2, eula=False)
            # 等待机器人完成:
            time.sleep(1.0)
        except Exception as e:
            print("[run_robot_demo] moveL init failed:", e)

        # 启动机械臂的servoL线程
        robot.start_servoL_radian(servo_queue)
        print("启动机械臂servoL线程")

        # 2) 设置 Ruckig 初始状态
        self.set_initial_current(init_pose)  # Ruckig 6维

        # 3) 启动 Ruckig 插值线程
        self.start(param_queue, servo_queue)
        print("启动ruckig线程")


        # 4) 启动随机目标生产线程(可选)
        stop_gen_event = threading.Event()
        print("启动随机目标生产线程")


        def gen_random_target():
            while not stop_gen_event.is_set():
                x = random.uniform(*xyz_range[0])
                y = random.uniform(*xyz_range[1])
                z = random.uniform(*xyz_range[2])
                # 如果你想随机rx,ry,rz也行。这里只用[0,0,0]为示例
                rx = init_pose[3]
                ry = init_pose[4]
                rz = init_pose[5]
                target_pos = [x, y, z, rx, ry, rz]
                param_queue.put(target_pos)
                time.sleep(target_update_interval)

        gen_thread = threading.Thread(target=gen_random_target, daemon=True)
        gen_thread.start()

        # 5) 消费 servo_queue里的插值结果 -> 调用 rtde_c.servoL (或 servoJ)
        #   在这里，你可以用 while循环 ~ total_time:
        start_time = time.time()

        while True:
            if time.time() - start_time > total_time:
                break
            # 根据你的系统要求, sleep一小段(例如 0.01s)
            time.sleep(0.01)

        # 6) 结束
        stop_gen_event.set()
        gen_thread.join()

        # 停止 Ruckig 线程
        self.end()
        print("[run_robot_demo] Done. Robot motion ended.")


    def run_robot(self,
                       param_queue,
                       servo_queue,
                       robot,
                       # xyz_range=([[-0.2, 0.2], [-0.2, 0.2], [0.1, 0.3]]),
                       init_pose=[0, 0, 0.1, 0, 0, 0],  # 6维 [x,y,z,rx,ry,rz]
                       # target_update_interval=1.0,
                       # total_time=30.0
                  ):
        """
        真实机械臂演示：让Ruckig生成插值点后，通过rtde_c控制机械臂。

        :param param_queue: 生产目标点的队列 (6维 [x,y,z,rx,ry,rz])
        :param servo_queue: Ruckig插值的输出队列
        :param rtde_c: 机械臂的控制对象, 例如 UR 的 RTDEControlInterface 实例
        :param xyz_range: 在此范围内随机生成 [x,y,z]；旋转可视你需要一并随机
        :param init_xyz: 机械臂初始末端姿态(笛卡尔+Rodrigues旋转)
        :param target_update_interval: 每隔多少秒往param_queue放新目标
        :param total_time: 运行时长
        """

        # 1) 设置机械臂初始位置(若需要先moveL到init_xyz)
        print("[run_robot_demo] Move to init position:", init_pose)
        try:
            robot.moveL(init_pose, 0.2, 0.2, eula=False)
            # 等待机器人完成:
            time.sleep(1.0)
        except Exception as e:
            print("[run_robot_demo] moveL init failed:", e)

        # 启动机械臂的servoL线程
        robot.start_servoL_radian(servo_queue)
        print("启动机械臂servoL线程")

        # 规划的时候使用rpy规划，移动的时候使用轴角移动
        rpy = axis_angle_to_rpy(init_pose[3:])


        # 2) 设置 Ruckig 初始状态
        # self.set_initial_current(init_pose)  # Ruckig 6维
        self.set_initial_current(init_pose[:3] + rpy)  # Ruckig 6维

        # 3) 启动 Ruckig 插值线程
        self.start(param_queue, servo_queue)
        print("启动ruckig线程")


        # 4) 启动随机目标生产线程(可选)
        # stop_gen_event = threading.Event()
        # print("启动随机目标生产线程")


        # def gen_random_target():
        #     while not stop_gen_event.is_set():
        #         x = random.uniform(*xyz_range[0])
        #         y = random.uniform(*xyz_range[1])
        #         z = random.uniform(*xyz_range[2])
        #         # 如果你想随机rx,ry,rz也行。这里只用[0,0,0]为示例
        #         rx = init_pose[3]
        #         ry = init_pose[4]
        #         rz = init_pose[5]
        #         target_pos = [x, y, z, rx, ry, rz]
        #         param_queue.put(target_pos)
        #         time.sleep(target_update_interval)
        #
        # gen_thread = threading.Thread(target=gen_random_target, daemon=True)
        # gen_thread.start()

        # 5) 消费 servo_queue里的插值结果 -> 调用 rtde_c.servoL (或 servoJ)
        #   在这里，你可以用 while循环 ~ total_time:
        start_time = time.time()

        while True:
            # if time.time() - start_time > total_time:
            #     break
            # 根据你的系统要求, sleep一小段(例如 0.01s)
            time.sleep(0.01)

        # 6) 结束
        # stop_gen_event.set()
        # gen_thread.join()

        # 停止 Ruckig 线程
        self.end()
        print("[run_robot_demo] Done. Robot motion ended.")


def demo():
    # 创建
    agent = RuckigCartesianThread(control_period=0.01)
    param_q = queue.Queue()
    servo_q = queue.Queue()

    # 启动线程 (尚未设置 initial)
    agent.start(param_q, servo_q)

    # 设置一次初始 current
    agent.set_initial_current([0.2, 0.0, 0.1, 0.0, 0.0, 0.0])  # [x,y,z,rx,ry,rz]

    # 给一些 target
    time.sleep(1)
    param_q.put([0.3, 0.0, 0.1, 0, 0, 1.57])  # 目标1
    time.sleep(2)
    param_q.put([0.15, 0.15, 0.2, 0, 0, 0])   # 目标2 (动态修改)

    # 演示拿插值结果
    for i in range(100):
        try:
            new_pos = servo_q.get(timeout=0.2)
            print(f"[demo] get pos={new_pos}")
        except queue.Empty:
            pass
        time.sleep(0.05)

    # 结束
    agent.end()
    print("[demo] Done.")

def demo_vis():
    # 1. 创建类实例
    agent = RuckigCartesianThread(control_period=0.01)

    # 2. 创建队列供调用
    param_queue = queue.Queue()
    servo_queue = queue.Queue()

    # 2. 直接调用 run_visualization()，演示60秒
    agent.run_visualization(
        param_queue,
        servo_queue,
        xyz_range=[[-0.5, 0.0], [-0.396, -0.266], [0.28, 0.58]],
        init_xyz=[-0.288, -0.234, 0.494, 2.886, -1.014, -0.139],
        target_update_interval=0.5,
        total_time=60
    )

    print("[main] Done.")


def demo_robot():
    robot = ur5RobotAgent("192.168.58.100")


    # 2) 创建 RuckigCartesianThread 实例
    agent = RuckigCartesianThread(control_period=0.008)

    # 3) 创建 param_queue, servo_queue
    param_queue = queue.Queue()
    servo_queue = queue.Queue()

    # 4) 调用 run_robot_demo
    # agent.run_robot_demo(param_queue,
    #                      servo_queue,
    #                      robot,
    #                      xyz_range=[[-0.5, 0.0], [-0.396, -0.266], [0.28, 0.58]],
    #                      init_pose=[-0.288, -0.234, 0.494, 2.886, -1.014, -0.139],
    #                      target_update_interval=0.1,
    #                      total_time=20.0)
    agent.run_robot(param_queue,
                         servo_queue,
                         robot,
                         init_pose=[-0.288, -0.234, 0.494, 2.883, -1.254, -0.005],
                         )


    print("[demo_robot] finished.")


if __name__ == "__main__":
    demo_robot()
    # demo_vis()
