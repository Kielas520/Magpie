"""
tracking_pkg.core
==================

算法层（与 ROS 解耦）的跟踪相关核心模块。

目前提供:
    - MultiTrackerModule: 基于 OpenCV 的多目标跟踪封装
"""

from .multi_tracker import MultiTrackerModule

__all__ = ["MultiTrackerModule"]

