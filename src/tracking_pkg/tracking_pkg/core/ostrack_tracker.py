import os
import sys

import cv2
import numpy as np

_OSTRACK_PRJ_DIR = os.environ.get(
    'OSTRACK_PATH',
    os.path.join(os.path.expanduser('~'), 'OSTrack'),
)
if _OSTRACK_PRJ_DIR not in sys.path:
    sys.path.insert(0, _OSTRACK_PRJ_DIR)

from lib.test.parameter.ostrack import parameters as ostrack_params
from lib.test.tracker.ostrack import OSTrack as _OSTrack


class OSTrackModel:
    """Shared OSTrack model loaded once, reused across tracking sessions."""

    def __init__(self, config: str, checkpoint: str, device: str = 'cuda'):
        params = ostrack_params(config)
        params.checkpoint = checkpoint
        params.debug = False
        params.save_all_boxes = False

        self._tracker = _OSTrack(params, 'magpie')
        if device == 'cuda':
            self._tracker.network = self._tracker.network.cuda()
            self._tracker.output_window = self._tracker.output_window.cuda()
        else:
            self._tracker.network = self._tracker.network.cpu()
            self._tracker.output_window = self._tracker.output_window.cpu()

        self._device = device

    def create_session(self) -> '_OSTrackSession':
        return _OSTrackSession(self._tracker)


class _OSTrackSession:
    """Lightweight per-object session sharing the model."""

    def __init__(self, tracker: _OSTrack):
        self._tracker = tracker
        self._initialized = False

    def init(self, frame_bgr: np.ndarray, bbox: tuple) -> None:
        self._z_dict1 = None
        self._box_mask_z = None
        self._state = None
        self._frame_id = 0

        rgb = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2RGB)
        self._tracker.initialize(rgb, {'init_bbox': list(bbox)})
        self._z_dict1 = self._tracker.z_dict1
        self._box_mask_z = self._tracker.box_mask_z
        self._state = self._tracker.state
        self._frame_id = self._tracker.frame_id
        self._initialized = True

    def update(self, frame_bgr: np.ndarray):
        if not self._initialized:
            return False, None
        try:
            rgb = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2RGB)
            self._tracker.z_dict1 = self._z_dict1
            self._tracker.box_mask_z = self._box_mask_z
            self._tracker.state = self._state
            self._tracker.frame_id = self._frame_id

            out = self._tracker.track(rgb)

            self._z_dict1 = self._tracker.z_dict1
            self._box_mask_z = self._tracker.box_mask_z
            self._state = self._tracker.state
            self._frame_id = self._tracker.frame_id

            bbox = out.get('target_bbox')
            if bbox is not None and len(bbox) == 4:
                return True, [float(v) for v in bbox]
            return False, None
        except Exception:
            return False, None


class OSTrackAdapter:
    """Single-object adapter. For multi-object, use OSTrackModel.create_session()."""

    def __init__(self, config: str, checkpoint: str, device: str = 'cuda'):
        self._model = OSTrackModel(config, checkpoint, device)
        self._session = self._model.create_session()

    def init(self, frame_bgr: np.ndarray, bbox: tuple) -> None:
        self._session.init(frame_bgr, bbox)

    def update(self, frame_bgr: np.ndarray):
        return self._session.update(frame_bgr)
