from typing import Literal, Any


class FPResponse:
    def __init__(
        self,
        status: Literal["ok", "error"],
        pose: list | None = None,
        quality: dict | None = None,
        lost: bool = False,
        reason: str = "",
        bbox: list | None = None,
        error: str = "",
    ):
        self.status = status
        self.pose = pose
        self.quality = quality or {}
        self.lost = lost
        self.reason = reason
        self.bbox = bbox
        self.error = error

    def to_dict(self) -> dict:
        d = {"status": self.status}
        if self.status == "ok":
            if self.pose is not None:
                d["pose"] = self.pose
            if self.quality:
                d["quality"] = self.quality
            d["lost"] = self.lost
            if self.reason:
                d["reason"] = self.reason
            if self.bbox is not None:
                d["bbox"] = self.bbox
        else:
            d["error"] = self.error
        return d


def ok_response(pose: list = None, quality: dict = None, lost: bool = False, reason: str = "", bbox: list = None) -> dict:
    return FPResponse("ok", pose=pose, quality=quality, lost=lost, reason=reason, bbox=bbox).to_dict()


def error_response(msg: str) -> dict:
    return FPResponse("error", error=msg).to_dict()
