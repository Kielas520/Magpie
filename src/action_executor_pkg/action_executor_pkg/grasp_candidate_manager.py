"""
GraspCandidateManager: 管理抓取候选缓存，提供查询接口

职责：
- 订阅 /graspnet/grasps topic
- 维护最新抓取候选列表
- 提供 get_best_grasp()、get_grasps() 等查询接口
- 处理候选超时
"""

import time
import threading
from rclpy.node import Node
from rclpy.duration import Duration
from magpie_interfaces.msg import GraspCandidateArray, GraspCandidate
from geometry_msgs.msg import PoseStamped


class GraspCandidateManager:

    def __init__(self, node: Node, timeout_sec: float = 3.0):
        self.node = node
        self.timeout_sec = timeout_sec
        self._lock = threading.Lock()
        self._latest_grasps: GraspCandidateArray | None = None
        self._last_update_time: float | None = None

        self._sub = node.create_subscription(
            GraspCandidateArray,
            "/graspnet/grasps",
            self._grasp_callback,
            5,
        )
        node.get_logger().info(
            f"GraspCandidateManager initialized (timeout: {timeout_sec}s)"
        )

    def _grasp_callback(self, msg: GraspCandidateArray) -> None:
        with self._lock:
            self._latest_grasps = msg
            self._last_update_time = time.monotonic()
            if len(msg.grasps) > 0:
                best = msg.grasps[0]
                self.node.get_logger().debug(
                    f"Received {len(msg.grasps)} grasp candidates, "
                    f"best score={best.score:.3f} "
                    f"@ ({best.pose.position.x:.3f}, {best.pose.position.y:.3f}, {best.pose.position.z:.3f})"
                )

    def _is_stale(self) -> bool:
        if self._last_update_time is None:
            return True
        return time.monotonic() - self._last_update_time > self.timeout_sec

    def get_best_grasp(self) -> GraspCandidate | None:
        with self._lock:
            if self._latest_grasps is None or self._is_stale():
                return None
            if len(self._latest_grasps.grasps) == 0:
                return None
            return self._latest_grasps.grasps[0]

    def get_grasps(self) -> GraspCandidateArray | None:
        with self._lock:
            if self._latest_grasps is None or self._is_stale():
                return None
            return self._latest_grasps

    def get_best_grasp_as_posestamped(self) -> PoseStamped | None:
        gc = self.get_best_grasp()
        if gc is None:
            return None
        ps = PoseStamped()
        ps.header = gc.header
        ps.pose = gc.pose
        return ps

    def wait_for_grasp(
        self,
        timeout_sec: float = 5.0,
        min_score: float = 0.0,
    ) -> GraspCandidate | None:
        deadline = time.monotonic() + max(0.0, float(timeout_sec))
        while time.monotonic() < deadline:
            gc = self.get_best_grasp()
            if gc is not None and gc.score >= min_score:
                return gc
            time.sleep(0.05)
        return self.get_best_grasp()

    def has_grasp(self, min_score: float = 0.0) -> bool:
        gc = self.get_best_grasp()
        return gc is not None and gc.score >= min_score
