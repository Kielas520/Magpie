import logging
from pathlib import Path
from typing import Optional

import numpy as np
import torch
from omegaconf import OmegaConf, DictConfig

logger = logging.getLogger(__name__)

_CUTIE_SRC = Path(__file__).parent.parent / "cutie"
_CUTIE_MODELS = Path(__file__).parent.parent / "models" / "cutie"

if not _CUTIE_SRC.exists():
    _p = Path(__file__).resolve().parent
    for _ in range(10):
        _p = _p.parent
        _try = _p / "src" / "foundationpose_pkg" / "cutie"
        if _try.exists():
            _CUTIE_SRC = _try
            _CUTIE_MODELS = _p / "src" / "foundationpose_pkg" / "models" / "cutie"
            break

if str(_CUTIE_SRC) not in __import__("sys").path:
    __import__("sys").path.insert(0, str(_CUTIE_SRC.parent))


def _build_eval_cfg(fast: bool = False) -> DictConfig:
    cfg = OmegaConf.create({
        "mem_every": 5,
        "stagger_updates": 10 if fast else 5,
        "chunk_size": -1,
        "max_internal_size": -1,
        "flip_aug": False,
        "max_mem_frames": 3 if fast else 5,
        "top_k": 10 if fast else 30,
        "save_aux": False,
        "use_long_term": False,
        "amp": False,
        "long_term": {
            "count_usage": True,
            "max_mem_frames": 10,
            "min_mem_frames": 5,
            "num_prototypes": 128,
            "max_num_tokens": 10000,
            "buffer_tokens": 2000,
        },
        "model": {
            "pixel_mean": [0.485, 0.456, 0.406],
            "pixel_std": [0.229, 0.224, 0.225],
            "pixel_dim": 256,
            "key_dim": 64,
            "value_dim": 256,
            "sensory_dim": 256,
            "embed_dim": 256,
            "pixel_pe_scale": 32,
            "pixel_pe_temperature": 128,
            "pixel_encoder": {
                "type": "resnet50",
                "ms_dims": [1024, 512, 256],
            },
            "mask_encoder": {
                "type": "resnet18",
                "final_dim": 256,
            },
            "mask_decoder": {
                "up_dims": [256, 128, 128],
            },
            "object_transformer": {
                "embed_dim": 256,
                "ff_dim": 2048,
                "num_heads": 8,
                "num_blocks": 3,
                "num_queries": 16,
                "read_from_pixel": {
                    "input_norm": False,
                    "input_add_pe": False,
                    "add_pe_to_qkv": [True, True, False],
                },
                "read_from_past": {
                    "add_pe_to_qkv": [True, True, False],
                },
                "read_from_memory": {
                    "add_pe_to_qkv": [True, True, False],
                },
                "read_from_query": {
                    "add_pe_to_qkv": [True, True, False],
                    "output_norm": False,
                },
                "query_self_attention": {
                    "add_pe_to_qkv": [True, True, False],
                },
                "pixel_self_attention": {
                    "add_pe_to_qkv": [True, True, False],
                },
            },
            "object_summarizer": {
                "embed_dim": 256,
                "num_summaries": 16,
                "add_pe": True,
            },
            "aux_loss": {
                "sensory": {"enabled": True, "weight": 0.01},
                "query": {"enabled": True, "weight": 0.01},
            },
        },
    })
    return cfg


class CutieEngine:
    _models = {}
    _configs = {}
    _device = "cuda" if torch.cuda.is_available() else "cpu"

    def __init__(self, seg_threshold: float = 0.1, max_internal_size: int = 480,
                 fast: bool = False):
        from cutie.inference.inference_core import InferenceCore

        self._fast = fast
        model, cfg = self._get_model(fast)
        self._model = model
        self._processor = InferenceCore(model, cfg=cfg)
        self._processor.max_internal_size = max_internal_size
        self._max_internal_size = max_internal_size
        self._seg_threshold = seg_threshold
        self._initialized = False

    @classmethod
    def _get_model(cls, fast: bool = False):
        key = "fast" if fast else "base"
        if key not in cls._models:
            from cutie.model.cutie import CUTIE

            cfg = _build_eval_cfg(fast=fast)
            if fast:
                logger.info("fast mode ON: max_mem=3, top_k=10, stagger_updates=10")
            cls._configs[key] = cfg

            logger.info("loading Cutie model (%s)...", key)
            model = CUTIE(cfg).to(cls._device).eval()

            logger.info("Cutie model instantiated on %s", cls._device)
            if torch.cuda.is_available():
                logger.info("GPU memory after model .to(): allocated=%.2fG reserved=%.2fG",
                            torch.cuda.memory_allocated() / 1024**3,
                            torch.cuda.memory_reserved() / 1024**3)

            weights_path = _CUTIE_MODELS / "cutie-base-mega.pth"
            if not weights_path.exists():
                raise FileNotFoundError(
                    f"Cutie weights not found at {weights_path}. "
                    f"Download from https://github.com/hkchengrex/Cutie/releases"
                )
            model_weights = torch.load(str(weights_path), map_location=cls._device,
                                       weights_only=False)
            model.load_weights(model_weights)
            logger.info("Cutie model loaded (%.1fM params)",
                        sum(p.numel() for p in model.parameters()) / 1e6)
            if torch.cuda.is_available():
                logger.info("GPU memory after model load: "
                            "allocated=%.2fG reserved=%.2fG",
                            torch.cuda.memory_allocated() / 1024**3,
                            torch.cuda.memory_reserved() / 1024**3)
            del model_weights

            cls._models[key] = model

        return cls._models[key], cls._configs[key]

    # ----------------------------------------------------------------
    #  Public API
    # ----------------------------------------------------------------

    def initialize(self, image_bgr: np.ndarray, mask: np.ndarray) -> np.ndarray:
        image_tensor = self._prep_image(image_bgr)
        mask_tensor = torch.from_numpy(mask.astype(np.int64)).to(image_tensor.device)

        with torch.inference_mode():
            prob = self._processor.step(
                image_tensor, mask_tensor, objects=[1], idx_mask=True
            )
            mask_out = self._processor.output_prob_to_mask(
                prob, segment_threshold=self._seg_threshold
            )
        self._initialized = True
        return mask_out.cpu().numpy().astype(np.uint8)

    def track(self, image_bgr: np.ndarray) -> Optional[np.ndarray]:
        if not self._initialized:
            logger.warning("CutieEngine.track() called before initialize()")
            return None

        image_tensor = self._prep_image(image_bgr)

        with torch.inference_mode():
            prob = self._processor.step(image_tensor)
            mask = self._processor.output_prob_to_mask(
                prob, segment_threshold=self._seg_threshold
            )
        mask_np = mask.cpu().numpy().astype(np.uint8)
        return mask_np

    def reset(self) -> None:
        self._processor.clear_memory()
        self._initialized = False

    @property
    def is_initialized(self) -> bool:
        return self._initialized

    # ----------------------------------------------------------------
    #  Internal
    # ----------------------------------------------------------------

    @staticmethod
    def _prep_image(bgr: np.ndarray) -> torch.Tensor:
        rgb = bgr[..., ::-1].copy()
        tensor = torch.from_numpy(rgb).permute(2, 0, 1).float() / 255.0
        return tensor.to(CutieEngine._device)
