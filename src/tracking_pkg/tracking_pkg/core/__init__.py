"""
tracking_pkg.core
==================

算法层（与 ROS 解耦）的跟踪相关核心模块。

目前提供:
    - OSTrackModel: 共享 OSTrack 模型加载（单例复用）
    - OSTrackAdapter: 单对象 CV2 兼容适配器
"""

from .ostrack_tracker import OSTrackModel, OSTrackAdapter

__all__ = ["OSTrackModel", "OSTrackAdapter"]
