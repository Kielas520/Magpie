import logging
import os
import sys

import numpy as np
import torch

code_dir = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, f"{code_dir}/../../")

log = logging.getLogger(__name__)


class ORTScorerBackbone:
    def __init__(self, onnx_path: str, device_id: int = 0):
        import onnxruntime as ort

        providers = [
            ("CUDAExecutionProvider", {"device_id": device_id}),
            "CPUExecutionProvider",
        ]
        opts = ort.SessionOptions()
        opts.graph_optimization_level = ort.GraphOptimizationLevel.ORT_ENABLE_ALL
        self._session = ort.InferenceSession(onnx_path, sess_options=opts, providers=providers)
        self._device = f"cuda:{device_id}" if device_id >= 0 else "cpu"

    def __call__(self, A: torch.Tensor, B: torch.Tensor) -> torch.Tensor:
        ort_inputs = {
            "A": A.cpu().numpy(),
            "B": B.cpu().numpy(),
        }
        outputs = self._session.run(None, ort_inputs)
        return torch.as_tensor(outputs[0], device=self._device)


class ORTRefinerBackbone:
    def __init__(self, onnx_path: str, device_id: int = 0):
        import onnxruntime as ort

        providers = [
            ("CUDAExecutionProvider", {"device_id": device_id}),
            "CPUExecutionProvider",
        ]
        opts = ort.SessionOptions()
        opts.graph_optimization_level = ort.GraphOptimizationLevel.ORT_ENABLE_ALL
        self._session = ort.InferenceSession(onnx_path, sess_options=opts, providers=providers)
        self._device = f"cuda:{device_id}" if device_id >= 0 else "cpu"

    def __call__(self, A: torch.Tensor, B: torch.Tensor):
        ort_inputs = {
            "A": A.cpu().numpy(),
            "B": B.cpu().numpy(),
        }
        outputs = self._session.run(None, ort_inputs)
        return (
            torch.as_tensor(outputs[0], device=self._device),
            torch.as_tensor(outputs[1], device=self._device),
        )
