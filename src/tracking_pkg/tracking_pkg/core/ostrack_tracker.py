import os
import sys

import cv2
import numpy as np
import torch
import torch.nn.functional as F

_OSTRACK_PRJ_DIR = os.environ.get(
    'OSTRACK_PATH',
    os.path.join(os.path.expanduser('~'), 'OSTrack'),
)
if _OSTRACK_PRJ_DIR not in sys.path:
    sys.path.insert(0, _OSTRACK_PRJ_DIR)

from lib.test.parameter.ostrack import parameters as ostrack_params
from lib.config.ostrack.config import cfg, update_config_from_file
from lib.test.tracker.ostrack import OSTrack as _OSTrack


def _interpolate_pos_embed(checkpoint_path: str, target_config_yaml: str) -> dict:
    """Load 384-model weights and interpolate pos_embeds for 256 config."""
    ckpt = torch.load(checkpoint_path, map_location='cpu')

    if 'backbone.pos_embed_z' not in ckpt.get('net', ckpt):
        return ckpt

    net = ckpt.get('net', ckpt)
    old_pe_z = net['backbone.pos_embed_z']
    old_pe_x = net['backbone.pos_embed_x']

    old_hz = int(np.sqrt(old_pe_z.shape[1]))
    old_hx = int(np.sqrt(old_pe_x.shape[1]))

    update_config_from_file(target_config_yaml)
    new_hz = cfg.TEST.TEMPLATE_SIZE // cfg.MODEL.BACKBONE.STRIDE
    new_hx = cfg.TEST.SEARCH_SIZE // cfg.MODEL.BACKBONE.STRIDE

    if old_hz == new_hz and old_hx == new_hx:
        return ckpt

    def _resize_pe(pe, old_h, new_h):
        b, n, c = pe.shape
        pe_2d = pe.reshape(b, old_h, old_h, c).permute(0, 3, 1, 2)
        pe_new = F.interpolate(pe_2d, size=(new_h, new_h), mode='bicubic',
                               align_corners=False)
        return pe_new.permute(0, 2, 3, 1).reshape(b, new_h * new_h, c)

    net['backbone.pos_embed_z'] = _resize_pe(old_pe_z, old_hz, new_hz)
    net['backbone.pos_embed_x'] = _resize_pe(old_pe_x, old_hx, new_hx)

    return ckpt


class OSTrackModel:
    """Shared OSTrack model loaded once, reused across tracking sessions."""

    def __init__(self, config: str, checkpoint: str, device: str = 'cuda',
                 interpolate_pos_embed: bool = True):
        params = ostrack_params(config)

        if interpolate_pos_embed and checkpoint:
            config_yaml = os.path.join(
                _OSTRACK_PRJ_DIR, 'experiments', 'ostrack', f'{config}.yaml',
            )
            if os.path.exists(config_yaml):
                ckpt = _interpolate_pos_embed(checkpoint, config_yaml)
                patched_path = checkpoint + '.interp256'
                torch.save(ckpt, patched_path)
                params.checkpoint = patched_path
            else:
                params.checkpoint = checkpoint
        else:
            params.checkpoint = checkpoint

        params.debug = False
        params.save_all_boxes = False

        self._tracker = _OSTrack(params, 'magpie')
        if device == 'cuda':
            self._tracker.network = self._tracker.network.cuda()
            self._tracker.output_window = self._tracker.output_window.cuda()
        self._device = device

    def create_session(self) -> '_OSTrackSession':
        return _OSTrackSession(self._tracker)


class _OSTrackSession:
    """Lightweight per-object session sharing the model."""

    def __init__(self, tracker):
        self._tracker = tracker
        self._initialized = False
        self._rgb_buf = None

    def init(self, frame_bgr: np.ndarray, bbox: tuple) -> None:
        self._z_dict1 = None
        self._box_mask_z = None
        self._state = None
        self._frame_id = 0

        rgb = self._to_rgb(frame_bgr)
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
            rgb = self._to_rgb(frame_bgr)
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

    def _to_rgb(self, bgr: np.ndarray) -> np.ndarray:
        h, w = bgr.shape[:2]
        if self._rgb_buf is None or self._rgb_buf.shape != (h, w, 3):
            self._rgb_buf = np.empty((h, w, 3), dtype=np.uint8)
        cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB, dst=self._rgb_buf)
        return self._rgb_buf


class OSTrackAdapter:
    """Single-object adapter. For multi-object, use OSTrackModel.create_session()."""

    def __init__(self, config: str, checkpoint: str, device: str = 'cuda'):
        self._model = OSTrackModel(config, checkpoint, device)
        self._session = self._model.create_session()

    def init(self, frame_bgr: np.ndarray, bbox: tuple) -> None:
        self._session.init(frame_bgr, bbox)

    def update(self, frame_bgr: np.ndarray):
        return self._session.update(frame_bgr)
