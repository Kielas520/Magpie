"""Object pose manager — subscribes /object_pose/predicted + fallback, Lock-protected cache."""

import collections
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
        self._dims: dict[str, list] = {}
        self._frame: dict[str, str] = {}
        self._lock = threading.Lock()
        self._use_predicted_pose = use_predicted_pose
        self._last_primary_time = 0.0
        # 新位姿通知队列: ROS 回调写入, 外部消费 (同一线程或带锁)
        self.pose_queue: collections.deque = collections.deque(maxlen=20)
        self._queue_lock = threading.Lock()

        if use_predicted_pose:
            self._sub = node.create_subscription(
                ObjectPoseArray, topic, self._on_primary, 10)
            if fallback_topic and fallback_topic != topic:
                self._fallback_sub = node.create_subscription(
                    ObjectPoseArray, fallback_topic, self._on_fallback, 10)
            else:
                self._fallback_sub = None
        else:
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
                if hasattr(obj, 'dimensions') and len(obj.dimensions) >= 3:
                    self._dims[obj.item] = list(obj.dimensions)
                self._frame[obj.item] = msg.header.frame_id
        # 推入对象名到通知队列
        with self._queue_lock:
            for obj in msg.objects:
                if obj.item not in self.pose_queue:
                    self.pose_queue.append(obj.item)

    def _on_fallback(self, msg: ObjectPoseArray):
        if self._use_predicted_pose and (time.monotonic() - self._last_primary_time < 1.0):
            return
        with self._lock:
            for obj in msg.objects:
                ps = PoseStamped()
                ps.header = msg.header
                ps.pose = obj.pose
                self._cache[obj.item] = ps
                if hasattr(obj, 'dimensions') and len(obj.dimensions) >= 3:
                    self._dims[obj.item] = list(obj.dimensions)
                self._frame[obj.item] = msg.header.frame_id
        with self._queue_lock:
            for obj in msg.objects:
                if obj.item not in self.pose_queue:
                    self.pose_queue.append(obj.item)

    def pop_notify(self) -> str | None:
        """消费一条位姿通知 (线程安全)。"""
        with self._queue_lock:
            return self.pose_queue.popleft() if self.pose_queue else None

    def get_pose(self, name: str, timeout_sec: float) -> PoseStamped | None:
        with self._lock:
            pose = self._cache.get(name)
        if pose is None:
            return None
        age = self._node.get_clock().now() - rclpy.time.Time.from_msg(pose.header.stamp)
        if age.nanoseconds * 1e-9 > timeout_sec:
            return None
        return pose

    def get_dims(self, name: str) -> list | None:
        with self._lock:
            return list(self._dims[name]) if name in self._dims else None

    def get_frame(self, name: str) -> str:
        with self._lock:
            return self._frame.get(name, 'base_link')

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
            self._dims.clear()
            self._frame.clear()
            self._last_primary_time = 0.0
