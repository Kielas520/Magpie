"""Object pose manager — subscribes /object_pose/predicted + fallback, Lock-protected cache."""

import threading
import time
import rclpy
from rclpy.node import Node
from magpie_interfaces.msg import ObjectPoseArray
from geometry_msgs.msg import PoseStamped


class PoseManager:
    def __init__(self, node: Node, topic: str, fallback_topic: str, use_predicted_pose: bool = True):
        self._node = node
        self._cache: dict[str, PoseStamped] = {}
        self._lock = threading.Lock()
        self._use_predicted_pose = use_predicted_pose
        self._last_primary_time = 0.0

        if use_predicted_pose:
            # Subscribe to the predicted pose topic as primary
            self._sub = node.create_subscription(
                ObjectPoseArray, topic, self._on_primary, 10)
            # Subscribe to fallback as backup, but only use it if predicted is dead
            if fallback_topic and fallback_topic != topic:
                self._fallback_sub = node.create_subscription(
                    ObjectPoseArray, fallback_topic, self._on_fallback, 10)
            else:
                self._fallback_sub = None
        else:
            # Subscribe ONLY to the fallback topic (the raw target topic)
            self._sub = node.create_subscription(
                ObjectPoseArray, fallback_topic, self._on_primary, 10)
            self._fallback_sub = None

    def _on_primary(self, msg: ObjectPoseArray):
        self._last_primary_time = time.monotonic()
        with self._lock:
            for obj in msg.objects:
                ps = PoseStamped()
                ps.header = msg.header
                ps.pose = obj.pose
                self._cache[obj.item] = ps

    def _on_fallback(self, msg: ObjectPoseArray):
        # Only use fallback if we haven't received a predicted message in the last 1.0 second
        if self._use_predicted_pose and (time.monotonic() - self._last_primary_time < 1.0):
            return
        with self._lock:
            for obj in msg.objects:
                ps = PoseStamped()
                ps.header = msg.header
                ps.pose = obj.pose
                self._cache[obj.item] = ps

    def get_pose(self, name: str, timeout_sec: float) -> PoseStamped | None:
        with self._lock:
            pose = self._cache.get(name)
        if pose is None:
            return None
        age = self._node.get_clock().now() - rclpy.time.Time.from_msg(pose.header.stamp)
        if age.nanoseconds * 1e-9 > timeout_sec:
            return None
        return pose

    def wait_for_pose(self, name: str, timeout_sec: float, poll_sec: float) -> PoseStamped | None:
        import time
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            pose = self.get_pose(name, timeout_sec)
            if pose is not None:
                return pose
            time.sleep(poll_sec)
        return None

    def clear(self):
        with self._lock:
            self._cache.clear()
            self._last_primary_time = 0.0
