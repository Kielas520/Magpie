#!/usr/bin/env python3
"""
kalman_predictor_node — 结合前馈预测与动态参数热更新的 6D 卡尔曼滤波节点。

输入: /object_pose/target     (ObjectPoseArray, 包含低通滤波的原始视觉位姿)
输出: /object_pose/predicted  (ObjectPoseArray, 状态机拦截/前馈延时补偿后的未来位姿)
"""

import numpy as np
import rclpy
import time as _time
from rclpy.node import Node
from rclpy.qos import QoSProfile, HistoryPolicy, ReliabilityPolicy
from rcl_interfaces.msg import SetParametersResult
from rclpy.parameter import Parameter
from visualization_msgs.msg import Marker, MarkerArray
from magpie_interfaces.srv import StopTracking
from magpie_interfaces.msg import ObjectPoseArray, ObjectPose
from kalman_predictor.kalman6D import Kalman6D


class KalmanPredictorNode(Node):

    def __init__(self):
        super().__init__("kalman_predictor_node")

        # ── 1. 声明参数（建立与 YAML 的映射通道） ───────────────────────────────
        self.declare_parameter("predict_mode", "hybrid")         
        self.declare_parameter("manual_predict_time", 0.1)       
        self.declare_parameter("lost_timeout_sec", 0.5)          
        self.declare_parameter("publish_rate", 30.0)             
        
        # 平移噪声参数
        self.declare_parameter("q_pos_xy", 1e-3)                 # XY 位置过程噪声
        self.declare_parameter("q_pos_z", 1e-3)                  # Z 位置过程噪声
        self.declare_parameter("q_vel_xy", 0.1)                  # XY 速度过程噪声
        self.declare_parameter("q_vel_z", 0.1)                   # Z 速度过程噪声
        self.declare_parameter("r_xy", 5e-3)                     # XY 观测噪声
        self.declare_parameter("r_z", 1e-2)                      # Z 观测噪声
        
        # 旋转噪声参数 (为 6D 版本新增)
        self.declare_parameter("q_rot", 1e-2)                    # 角度过程噪声
        self.declare_parameter("q_vel_rot", 0.1)                 # 角速度过程噪声
        self.declare_parameter("r_rot", 1e-2)                    # 角度观测噪声
        
        self.declare_parameter("max_jump_dist", 0.15)            

        # 缓存当前参数值
        self._predict_mode = self.get_parameter("predict_mode").value
        self._manual_time = self.get_parameter("manual_predict_time").value
        self._lost_timeout = self.get_parameter("lost_timeout_sec").value
        self._publish_rate = self.get_parameter("publish_rate").value
        
        self._q_pos_xy = self.get_parameter("q_pos_xy").value
        self._q_pos_z = self.get_parameter("q_pos_z").value
        self._q_vel_xy = self.get_parameter("q_vel_xy").value
        self._q_vel_z = self.get_parameter("q_vel_z").value
        self._r_xy = self.get_parameter("r_xy").value
        self._r_z = self.get_parameter("r_z").value
        
        self._q_rot = self.get_parameter("q_rot").value
        self._q_vel_rot = self.get_parameter("q_vel_rot").value
        self._r_rot = self.get_parameter("r_rot").value
        
        self._max_jump = self.get_parameter("max_jump_dist").value

        # ── 2. 注册动态调参回调（支持运行时 rqt_reconfigure 热更新） ───────────────
        self.add_on_set_parameters_callback(self._param_callback)

        # ── 3. 核心状态存储区（严格分离时间戳） ──────────────────────────────────
        self._trackers: dict[str, Kalman6D] = {}
        # Watchdog: 仅在收到真实视觉数据时更新，用于判定超时消亡
        self._last_obs_time: dict[str, float] = {}       
        # Physics dt: 每次物理推演(真实收到或盲推)都会更新，用于计算 Kalman 步长
        self._last_predict_time: dict[str, float] = {}   
        
        self._observed: set = set() # 本周期内收到真实观测的目标集合

        # ── 4. 通信拓扑构建 ──────────────────────────────────────────────────
        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )

        self.create_subscription(
            ObjectPoseArray, "/object_pose/target",
            self._on_target, qos,
        )
        self._pub = self.create_publisher(
            ObjectPoseArray, "/object_pose/predicted", qos,
        )
        self._timer = self.create_timer(1.0 / self._publish_rate, self._timer_cb)

        # ── 5. 新增服务：停止滤波 / 清空历史 ──────────────────────────────────
        # 停止保护标志：防止 stop 后新到消息重新创建 tracker（恶性bug修复）
        self._stopped = False
        self._stop_time = 0.0
        self._stop_resume_timeout = 3.0
        self._stop_srv = self.create_service(StopTracking, "/kalman/stop", self._stop_callback)

        self.get_logger().info(
            f"Kalman Predictor Node initialized with 6D setup.\n"
            f"Mode: {self._predict_mode} | Manual Time: {self._manual_time}s | Rate: {self._publish_rate}Hz"
        )

        # 新增：RViz 可视化发布器
        self._marker_pub = self.create_publisher(
            MarkerArray, "/object_pose/predicted_markers", qos,
        )

    def _stop_callback(self, request, response):
        """服务回调：清空所有卡尔曼滤波器实例和历史状态，并设置停止标志"""
        count = len(self._trackers)
        self._trackers.clear()
        self._last_obs_time.clear()
        self._last_predict_time.clear()
        self._observed.clear()
        
        self._stopped = True
        self._stop_time = _time.monotonic()
        
        response.success = True
        response.message = f"Cleared {count} kalman trackers."
        self.get_logger().info(f"Kalman stop requested. {response.message}")
        return response

    def _param_callback(self, params: list[Parameter]):
        """处理外部动态参数变更，实时广播至所有存活的卡尔曼状态机中"""
        for p in params:
            if p.name == "predict_mode":
                self._predict_mode = p.value
                for kf in self._trackers.values():
                    kf.set_predict_mode(mode=self._predict_mode)
                self.get_logger().info(f"Parameter switch: predict_mode -> {self._predict_mode}")

            elif p.name == "manual_predict_time":
                self._manual_time = p.value
                for kf in self._trackers.values():
                    kf.set_predict_mode(mode=self._predict_mode, manual_time=self._manual_time)
                self.get_logger().info(f"Parameter switch: manual_predict_time -> {self._manual_time}s")

            elif p.name == "lost_timeout_sec":
                self._lost_timeout = p.value
            
            elif p.name == "publish_rate":
                self._publish_rate = p.value
                self._timer.cancel()
                self._timer = self.create_timer(1.0 / self._publish_rate, self._timer_cb)
                self.get_logger().info(f"Timer rescheduled: publish_rate -> {self._publish_rate}Hz")

            elif p.name == "q_pos_xy": self._q_pos_xy = p.value
            elif p.name == "q_pos_z": self._q_pos_z = p.value
            elif p.name == "q_vel_xy": self._q_vel_xy = p.value
            elif p.name == "q_vel_z": self._q_vel_z = p.value
            elif p.name == "r_xy": self._r_xy = p.value
            elif p.name == "r_z": self._r_z = p.value
            
            # 旋转参数热更新
            elif p.name == "q_rot": self._q_rot = p.value
            elif p.name == "q_vel_rot": self._q_vel_rot = p.value
            elif p.name == "r_rot": self._r_rot = p.value
            
            elif p.name == "max_jump_dist": self._max_jump = p.value

        return SetParametersResult(successful=True)

    def _on_target(self, msg: ObjectPoseArray):
        """订阅回调：处理真实观测帧，推进物理模型并实施滤波校准"""

        # 停止保护：stop 后拒绝处理在途/残留消息，防止 tracker 被重新创建
        if self._stopped:
            if _time.monotonic() - self._stop_time > self._stop_resume_timeout:
                self._stopped = False
                self.get_logger().info("Kalman predictor auto-resumed (stop timeout elapsed, expecting new session)")
            else:
                return

        now = self.get_clock().now().nanoseconds * 1e-9

        for obj in msg.objects:
            name = obj.item
            z_pos = np.array([obj.pose.position.x,
                              obj.pose.position.y,
                              obj.pose.position.z], dtype=np.float64)
            z_quat = np.array([obj.pose.orientation.x,
                               obj.pose.orientation.y,
                               obj.pose.orientation.z,
                               obj.pose.orientation.w], dtype=np.float64)

            if name not in self._trackers:
                # ── 新目标: 初始化 ──
                self._init_new_tracker(name, z_pos, z_quat)
            else:
                kf = self._trackers[name]
                # ── 异常保护：计算观测位置与平滑位置(x[0:3])的欧氏距离 ──
                dist = np.linalg.norm(z_pos - kf.X[np.array([0, 2, 4])])
                
                if dist > self._max_jump:
                    self.get_logger().warning(
                        f"跳变阻断: [{name}] 瞬移了 {dist:.3f}m (阈值 {self._max_jump}m)! "
                        f"强制重置该目标状态机..."
                    )
                    # 销毁旧实例并原地重建，状态机自动跌回 DETECTING(预热期)
                    self._init_new_tracker(name, z_pos, z_quat)
                else:
                    # ── 正常追踪: 先推演逝去的时间，再用观测点修正 ──
                    dt = now - self._last_predict_time.get(name, now)
                    if dt > 0.0:
                        kf.predict(dt, 
                                   pos_noise_xy=self._q_pos_xy, pos_noise_z=self._q_pos_z,
                                   vel_noise_xy=self._q_vel_xy, vel_noise_z=self._q_vel_z,
                                   rot_noise=self._q_rot, rot_vel_noise=self._q_vel_rot)
                    
                    kf.update(z_pos, z_quat, 
                              meas_noise_xy=self._r_xy, meas_noise_z=self._r_z,
                              meas_noise_rot=self._r_rot)

            # ── 统一更新状态字典 ──
            # 只要进了这个回调，就说明在本周期收到了真实的视觉数据
            self._last_predict_time[name] = now   # 刷新推演时间戳
            self._last_obs_time[name] = now       # 刷新存活(看门狗)时间戳
            self._observed.add(name)

    def _init_new_tracker(self, name: str, z_pos: np.ndarray, z_quat: np.ndarray):
        """辅助方法：初始化或重启目标追踪器"""
        self._trackers[name] = Kalman6D(
            init_pos=z_pos, init_quat=z_quat,
            predict_mode=self._predict_mode,
            manual_predict_time=self._manual_time
        )

    def _timer_cb(self):
        """定时器回调：处理超时剔除、短暂丢失时的匀速盲推，并向下游发布最终前馈位姿"""
        now = self.get_clock().now().nanoseconds * 1e-9

        arr = ObjectPoseArray()
        arr.header.stamp = self.get_clock().now().to_msg()
        arr.header.frame_id = "base_link"

        # 新增：用于可视化的 Marker 数组
        marker_arr = MarkerArray()

        to_remove = []

        for name, kf in list(self._trackers.items()):
            
            # ── 1. 生命周期看门狗 (严格使用真实的最后观测时间) ─────────────────
            time_since_obs = now - self._last_obs_time.get(name, now)
            if time_since_obs > self._lost_timeout:
                to_remove.append(name)
                continue

            # ── 2. 盲推处理 (触发 TMP_LOST 状态，无真实观测但未彻底超时) ───────
            if name not in self._observed:
                dt_predict = now - self._last_predict_time.get(name, now)
                if dt_predict > 0.0:
                    kf.predict(dt_predict, 
                               pos_noise_xy=self._q_pos_xy, pos_noise_z=self._q_pos_z,
                               vel_noise_xy=self._q_vel_xy, vel_noise_z=self._q_vel_z,
                               rot_noise=self._q_rot, rot_vel_noise=self._q_vel_rot)
                    self._last_predict_time[name] = now 

            # ── 3. 提取前馈位姿与透传姿态 ──────────────────────────────────
            # (底层 Kalman6D 会拦截 DETECTING 状态的预测请求，吐出纯平滑值)
            future_pos, future_quat = kf.get_future_pose()

            # ── 4. 装配 ROS 2 总线消息 ───────────────────────────────────
            obj_pose = ObjectPose()
            obj_pose.header = arr.header
            obj_pose.header.frame_id = "base_link"
            obj_pose.item = name
            
            obj_pose.pose.position.x = float(future_pos[0])
            obj_pose.pose.position.y = float(future_pos[1])
            obj_pose.pose.position.z = float(future_pos[2])
            
            # 从卡尔曼实例中获取透传的朝向
            obj_pose.pose.orientation.x = float(future_quat[0])
            obj_pose.pose.orientation.y = float(future_quat[1])
            obj_pose.pose.orientation.z = float(future_quat[2])
            obj_pose.pose.orientation.w = float(future_quat[3])
                
            arr.objects.append(obj_pose)

            # 新增：装配正常追踪状态的可视化 Marker (绿色的球体)
            marker = Marker()
            marker.header = arr.header
            marker.ns = "kalman_prediction"
            marker.id = abs(hash(name)) % 2147483647  # 将字符串名称哈希为唯一的整形 ID
            marker.type = Marker.SPHERE
            marker.action = Marker.ADD
            marker.pose = obj_pose.pose
            
            marker.scale.x = 0.1  # 直径 10cm
            marker.scale.y = 0.1
            marker.scale.z = 0.1
            
            marker.color.r = 0.0
            marker.color.g = 1.0
            marker.color.b = 0.0
            marker.color.a = 0.8
            
            # 双保险：即使节点崩溃未发 DELETE 指令，RViz 也会在略高于超时时间后自动清理它
            marker.lifetime.sec = int(self._lost_timeout) + 1
            
            marker_arr.markers.append(marker)

        # ── 5. 统一清理消亡目标 ─────────────────────────────────────────
        for name in to_remove:
            
            # 新增：装配清理指令 Marker
            del_marker = Marker()
            del_marker.header = arr.header
            del_marker.ns = "kalman_prediction"
            del_marker.id = abs(hash(name)) % 2147483647
            del_marker.action = Marker.DELETE
            marker_arr.markers.append(del_marker)

            del self._trackers[name]
            self._last_predict_time.pop(name, None)
            self._last_obs_time.pop(name, None)

        # 数据下发
        if arr.objects:
            self._pub.publish(arr)
            
        if marker_arr.markers:
            self._marker_pub.publish(marker_arr)

        self._observed.clear()


def main(args=None):
    rclpy.init(args=args)
    node = KalmanPredictorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()