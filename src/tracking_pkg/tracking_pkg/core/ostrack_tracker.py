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
from lib.train.data.processing_utils import sample_target
from lib.utils.box_ops import clip_box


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


def _gpu_has_tensor_cores() -> bool:
    """Detect whether the current GPU has Tensor Cores.

    Tensor Cores are available on:
    - Volta (SM 7.0): V100
    - Turing (SM 7.5): RTX 20xx, TITAN RTX (NOT GTX 16xx)
    - Ampere+ (SM 8.0+): RTX 30xx, A100, etc.

    GTX 1660 is SM 7.5 TU116 — Turing architecture WITHOUT Tensor Cores.
    """
    if not torch.cuda.is_available():
        return False
    major, minor = torch.cuda.get_device_capability()
    if major >= 8:
        return True
    if major == 7:
        if minor == 0:  # V100
            return True
        if minor == 5:
            # SM 7.5: RTX 20xx has Tensor Cores, GTX 16xx does not.
            # We use the device name as a heuristic.
            name = torch.cuda.get_device_name()
            if 'RTX' in name or 'TITAN' in name or 'Quadro RTX' in name:
                return True
            if 'GTX 16' in name:
                return False
            # For other SM 7.5 GPUs, assume no Tensor Cores (safer).
            return False
    return False


class OSTrackModel:
    """Shared OSTrack model loaded once, reused across tracking sessions.

    Supports batch inference and optional torch.compile.

    NOTE on GTX 1660 (no Tensor Cores):
    - FP16 autocast: DON'T use (4x slower than FP32).
    - torch.compile: marginal/no benefit (~0-5% at best), and the CE
      (Candidate Elimination) blocks are incompatible with static tracing.
      Default to False for safety.
    """

    def __init__(self, config: str, checkpoint: str, device: str = 'cuda',
                 interpolate_pos_embed: bool = True,
                 use_fp16: bool = False,
                 use_compile: bool = False):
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
        self._device = device
        self._use_fp16 = use_fp16
        self._use_compile = use_compile
        self._forward_fn = None  # cached compiled or raw forward

        if device == 'cuda':
            self._tracker.network = self._tracker.network.cuda()
            self._tracker.output_window = self._tracker.output_window.cuda()
            self._tracker.network.eval()

            if use_fp16 and not _gpu_has_tensor_cores():
                import logging
                logging.getLogger(__name__).warning(
                    'FP16 requested but GPU lacks Tensor Cores. '
                    'FP16 autocast may be SLOWER than FP32 on this GPU. '
                    'Consider use_compile=True instead.'
                )

            if use_compile:
                self._warmup_compile()

        # Shared RGB buffer for batch tracking
        self._rgb_buf = None

    def _warmup_compile(self):
        """Warm-up torch.compile by tracing the model with realistic inputs.

        The CE mask (box_mask_z) is a [1, 64] bool tensor, NOT None.
        Tracing with None and then calling with a tensor causes graph
        breaks → cache_size_limit exceeded → tracking silently fails.
        """
        try:
            import logging
            logger = logging.getLogger(__name__)
            logger.info('Warming up torch.compile (this may take ~10s)...')

            # Real shapes: template [1,3,128,128], search [1,3,256,256]
            dummy_t = torch.randn(1, 3, 128, 128, device=self._device)
            dummy_s = torch.randn(1, 3, 256, 256, device=self._device)
            # CE mask must be a bool tensor with the correct shape [1, Nz]
            # For template_size=128, stride=16 → feat_sz=8 → Nz=64
            dummy_ce = torch.zeros(1, 64, dtype=torch.bool, device=self._device)

            # Eager forward first to warm CUDA context
            with torch.no_grad():
                self._tracker.network.forward(
                    template=dummy_t, search=dummy_s, ce_template_mask=dummy_ce)

            if hasattr(torch, 'compile'):
                # mode='default' is safer than 'reduce-overhead' for models
                # with internal control flow (CE blocks).
                # dynamic=True allows batch size changes between calls.
                compiled = torch.compile(
                    self._tracker.network,
                    mode='default',
                    dynamic=True,
                )
                # Trace with CE mask present (the real case)
                with torch.no_grad():
                    compiled(template=dummy_t, search=dummy_s,
                             ce_template_mask=dummy_ce)
                self._forward_fn = compiled
                logger.info('torch.compile warmup complete.')
            else:
                self._forward_fn = None
                logger.info('torch.compile not available (PyTorch < 2.0).')

        except Exception as e:
            import logging
            logging.getLogger(__name__).warning(
                f'torch.compile warmup failed ({e}), '
                f'falling back to eager mode. Tracking will work normally.')
            self._forward_fn = None
            self._use_compile = False

    # ------------------------------------------------------------------
    #  Public API
    # ------------------------------------------------------------------

    def create_session(self) -> '_OSTrackSession':
        return _OSTrackSession(self._tracker)

    def track_batch(self, frame_bgr: np.ndarray,
                    sessions: list) -> list:
        """Track all objects in a single batched forward pass.

        Instead of calling track() N times sequentially, we batch all
        (template, search) pairs into one ViT forward pass.

        Benefits:
        - Single GPU kernel launch instead of N
        - Better GPU utilization for multi-object scenarios
        - Works with torch.compile for additional fusion

        Args:
            frame_bgr: current camera frame (H, W, 3) in BGR order.
            sessions: list of _OSTrackSession objects to update.

        Returns:
            List of (success: bool, bbox: [x,y,w,h] | None) matching sessions order.
        """
        if not sessions:
            return []

        rgb = self._to_rgb(frame_bgr)
        N = len(sessions)

        # ---- Phase 1: per-object preprocessing (~1ms each) ----
        template_tensors = [None] * N
        search_tensors = [None] * N
        resize_factors = [None] * N
        ce_masks = [None] * N
        states = [None] * N
        valid_mask = [False] * N

        for i, session in enumerate(sessions):
            if not session._initialized:
                continue
            try:
                self._tracker.z_dict1 = session._z_dict1
                self._tracker.box_mask_z = session._box_mask_z
                self._tracker.state = session._state
                self._tracker.frame_id = session._frame_id

                x_patch_arr, resize_factor, x_amask_arr = sample_target(
                    rgb, session._state,
                    self._tracker.params.search_factor,
                    output_sz=self._tracker.params.search_size,
                )
                search = self._tracker.preprocessor.process(
                    x_patch_arr, x_amask_arr)

                template_tensors[i] = session._z_dict1.tensors
                search_tensors[i] = search.tensors
                resize_factors[i] = resize_factor
                ce_masks[i] = session._box_mask_z
                states[i] = session._state
                valid_mask[i] = True
            except Exception:
                pass

        if not any(valid_mask):
            return [(False, None)] * N

        # ---- Phase 2: batched ViT forward (~62ms for B=3 on GTX 1660) ----
        valid_indices = [i for i, ok in enumerate(valid_mask) if ok]
        batch_t = torch.cat([template_tensors[i] for i in valid_indices], dim=0)
        batch_s = torch.cat([search_tensors[i] for i in valid_indices], dim=0)
        batch_ce = None
        if ce_masks[valid_indices[0]] is not None:
            batch_ce = torch.cat([ce_masks[i] for i in valid_indices], dim=0)

        with torch.no_grad():
            # FP16 autocast — only useful on GPUs with Tensor Cores
            if self._use_fp16:
                with torch.amp.autocast('cuda', enabled=True):
                    out_dict = self._do_forward(batch_t, batch_s, batch_ce)
            else:
                out_dict = self._do_forward(batch_t, batch_s, batch_ce)

        # ---- Phase 3: per-object post-processing (~1ms total) ----
        results = [(False, None)] * N
        B = len(valid_indices)
        feat_map_score = out_dict['score_map']
        feat_map_size = out_dict.get('size_map')
        feat_map_offset = out_dict.get('offset_map')
        output_window = self._tracker.output_window
        search_size = self._tracker.params.search_size
        H_img, W_img = frame_bgr.shape[:2]

        for b, i in enumerate(valid_indices):
            try:
                score_map = feat_map_score[b:b + 1]
                response = output_window * score_map
                sm = feat_map_size[b:b + 1] if feat_map_size is not None else None
                om = feat_map_offset[b:b + 1] if feat_map_offset is not None else None

                pred_boxes = self._tracker.network.box_head.cal_bbox(
                    response, sm, om)
                pred_boxes = pred_boxes.view(-1, 4)
                pred_box = (pred_boxes.mean(dim=0)
                            * search_size / resize_factors[i]).tolist()

                state = states[i]
                cx_prev = state[0] + 0.5 * state[2]
                cy_prev = state[1] + 0.5 * state[3]
                cx, cy, w, h = pred_box
                half_side = 0.5 * search_size / resize_factors[i]
                cx_real = cx + (cx_prev - half_side)
                cy_real = cy + (cy_prev - half_side)

                new_state = clip_box(
                    [cx_real - 0.5 * w, cy_real - 0.5 * h, w, h],
                    H_img, W_img, margin=10,
                )

                sessions[i]._state = list(new_state)
                sessions[i]._frame_id += 1
                results[i] = (True, [float(v) for v in new_state])
            except Exception:
                results[i] = (False, None)

        return results

    def _do_forward(self, template, search, ce_template_mask):
        """Call the (possibly compiled) network forward."""
        fn = self._forward_fn if self._forward_fn is not None else self._tracker.network
        return fn(template=template, search=search,
                  ce_template_mask=ce_template_mask)

    def _to_rgb(self, bgr: np.ndarray) -> np.ndarray:
        h, w = bgr.shape[:2]
        if self._rgb_buf is None or self._rgb_buf.shape != (h, w, 3):
            self._rgb_buf = np.empty((h, w, 3), dtype=np.uint8)
        cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB, dst=self._rgb_buf)
        return self._rgb_buf


class _OSTrackSession:
    """Lightweight per-object session sharing the model."""

    def __init__(self, tracker):
        self._tracker = tracker
        self._initialized = False
        self._rgb_buf = None
        # Snapshot state accessed by OSTrackModel.track_batch()
        self._z_dict1 = None
        self._box_mask_z = None
        self._state = None
        self._frame_id = 0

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
        """Single-object update (compatibility fallback)."""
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
    """Single-object adapter."""

    def __init__(self, config: str, checkpoint: str, device: str = 'cuda',
                 use_fp16: bool = False, use_compile: bool = True):
        self._model = OSTrackModel(config, checkpoint, device,
                                   use_fp16=use_fp16,
                                   use_compile=use_compile)
        self._session = self._model.create_session()

    def init(self, frame_bgr: np.ndarray, bbox: tuple) -> None:
        self._session.init(frame_bgr, bbox)

    def update(self, frame_bgr: np.ndarray):
        return self._session.update(frame_bgr)
