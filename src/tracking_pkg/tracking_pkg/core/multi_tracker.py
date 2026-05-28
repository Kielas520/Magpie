import cv2
from typing import List, Sequence, Tuple, Dict, Any


class MultiTrackerModule:
    """基于 OpenCV 的多目标跟踪模块（算法层，不依赖 ROS）。

    - 负责管理多个单目标 tracker 的创建、初始化和更新
    - 对外只暴露简单的 init_module / update 接口，方便在 ROS Node 中直接调用
    """

    def __init__(self, tracker_type: str = "CSRT") -> None:
        """
        :param tracker_type: 追踪器类型，可选 'CSRT', 'KCF', 'MIL' 等
        """
        self.tracker_type = tracker_type
        # 存储多个追踪器对象
        self.trackers: List[Any] = []

    def _create_single_tracker(self):
        """根据 OpenCV 版本和 tracker_type 创建单个追踪器实例。"""

        # OpenCV 新版本通常需要通过 legacy 模块来创建
        # 这里做一个兼容处理，如果没有 legacy 就退回旧接口
        if self.tracker_type == "CSRT":
            if hasattr(cv2, "legacy") and hasattr(cv2.legacy, "TrackerCSRT_create"):
                return cv2.legacy.TrackerCSRT_create()
            elif hasattr(cv2, "TrackerCSRT_create"):
                return cv2.TrackerCSRT_create()
        elif self.tracker_type == "KCF":
            if hasattr(cv2, "legacy") and hasattr(cv2.legacy, "TrackerKCF_create"):
                return cv2.legacy.TrackerKCF_create()
            elif hasattr(cv2, "TrackerKCF_create"):
                return cv2.TrackerKCF_create()

        # 备选：MIL
        if hasattr(cv2, "legacy") and hasattr(cv2.legacy, "TrackerMIL_create"):
            return cv2.legacy.TrackerMIL_create()
        elif hasattr(cv2, "TrackerMIL_create"):
            return cv2.TrackerMIL_create()

        raise RuntimeError("当前 OpenCV 版本不支持 CSRT/KCF/MIL Tracker 创建")

    def init_module(self, first_frame, bboxes: Sequence[Tuple[int, int, int, int]]) -> None:
        """初始化多目标跟踪模块。

        :param first_frame: 第一帧图像 (numpy array, BGR)
        :param bboxes: 初始框列表，格式为 [(x, y, w, h), ...]
        """
        self.trackers = []  # 清空旧的追踪器

        for bbox in bboxes:
            tracker = self._create_single_tracker()
            tracker.init(first_frame, tuple(bbox))
            self.trackers.append(tracker)

        print(f"[MultiTrackerModule] 成功初始化 {len(self.trackers)} 个追踪器 (type={self.tracker_type})")

    def update(self, frame) -> Tuple[bool, List[Dict[str, Any]]]:
        """更新所有追踪器。

        :param frame: 当前帧 (numpy array, BGR)
        :return: overall_success, results
                 - overall_success: 是否至少有一个 tracker 跟踪成功
                 - results: List[{'success': bool, 'bbox': (x, y, w, h) or None}]
        """
        any_success = False
        results: List[Dict[str, Any]] = []

        for tracker in self.trackers:
            success, bbox = tracker.update(frame)

            if success:
                any_success = True
                x, y, w, h = bbox
                res_bbox = (int(x), int(y), int(w), int(h))
                results.append({"success": True, "bbox": res_bbox})
            else:
                results.append({"success": False, "bbox": None})

        return any_success, results


__all__ = ["MultiTrackerModule"]

