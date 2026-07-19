import logging
import os
import sys

import numpy as np
import torch
import torch.nn as nn

code_dir = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, f"{code_dir}/../../")

log = logging.getLogger(__name__)

INPUT_RESIZE = (160, 160)
C_IN = 6
EMBED_DIM = 512


class ScorerExtractFeatWrapper(nn.Module):
    def __init__(self, score_net):
        super().__init__()
        self.model = score_net

    def forward(self, A, B):
        return self.model.extract_feat(A, B)


class ScorerEncoderWrapper(nn.Module):
    """Wrapper that stops BEFORE self-attention, avoiding MatMul nodes TRT can't handle.
    Returns the feature tensor (B*L, 400, 512). The caller runs
    self.att + mean manually in PyTorch."""

    def __init__(self, score_net):
        super().__init__()
        self._encoderA = score_net.encoderA
        self._encoderAB = score_net.encoderAB
        self._pos_embed = score_net.pos_embed

    def forward(self, A, B):
        bs = A.shape[0]
        x = torch.cat([A, B], dim=0)
        x = self._encoderA(x)
        a = x[:bs]
        b = x[bs:]
        ab = torch.cat((a, b), dim=1)
        ab = self._encoderAB(ab)
        ab = self._pos_embed(ab.reshape(bs, ab.shape[1], -1).permute(0, 2, 1))
        return ab


class RefineNetWrapper(nn.Module):
    def __init__(self, refiner):
        super().__init__()
        self.model = refiner

    def forward(self, A, B):
        output = self.model(A, B)
        return output["trans"], output["rot"]


class RefinerEncoderWrapper(nn.Module):
    """Wrapper that avoids dynamic split: processes A,B independently through encodeA,
    then concatenates features along channel dim, then encodeAB + pos_embed.
    Returns the feature tensor, keeping the transformer heads in PyTorch for flexibility."""

    def __init__(self, refiner):
        super().__init__()
        self.encodeA = refiner.encodeA
        self.encodeAB = refiner.encodeAB
        self.pos_embed = refiner.pos_embed

    def forward(self, A, B):
        a = self.encodeA(A)
        b = self.encodeA(B)
        ab = torch.cat((a, b), dim=1).contiguous()
        ab = self.encodeAB(ab)
        bs = ab.shape[0]
        ab = self.pos_embed(ab.reshape(bs, ab.shape[1], -1).permute(0, 2, 1))
        return ab


def export_scorer_extract_feat(scorer_model, output_path: str, opset_version: int = 17):
    wrapper = ScorerExtractFeatWrapper(scorer_model).cuda().eval()
    bs = 4
    A = torch.randn(bs, C_IN, *INPUT_RESIZE, device="cuda")
    B = torch.randn(bs, C_IN, *INPUT_RESIZE, device="cuda")

    torch.onnx.export(
        wrapper,
        (A, B),
        output_path,
        input_names=["A", "B"],
        output_names=["feats"],
        dynamic_axes={"A": {0: "batch"}, "B": {0: "batch"}, "feats": {0: "batch"}},
        dynamo=False,
        opset_version=opset_version,
    )
    log.info("Scorer extract_feat exported to %s", output_path)


def export_scorer_encoder(scorer_model, output_path: str, opset_version: int = 17):
    """Export scorer CNN backbone WITHOUT self-attention (TRT-compatible)."""
    wrapper = ScorerEncoderWrapper(scorer_model).cuda().eval()
    bs = 4
    A = torch.randn(bs, C_IN, *INPUT_RESIZE, device="cuda")
    B = torch.randn(bs, C_IN, *INPUT_RESIZE, device="cuda")

    torch.onnx.export(
        wrapper,
        (A, B),
        output_path,
        input_names=["A", "B"],
        output_names=["feats"],
        dynamic_axes={"A": {0: "batch"}, "B": {0: "batch"}, "feats": {0: "batch", 1: "seq"}},
        dynamo=False,
        opset_version=opset_version,
    )
    log.info("Scorer encoder (no attention) exported to %s", output_path)


def export_refiner(refiner_model, output_path: str, opset_version: int = 17):
    wrapper = RefineNetWrapper(refiner_model).cuda().eval()
    bs = 4
    A = torch.randn(bs, C_IN, *INPUT_RESIZE, device="cuda")
    B = torch.randn(bs, C_IN, *INPUT_RESIZE, device="cuda")

    torch.onnx.export(
        wrapper,
        (A, B),
        output_path,
        input_names=["A", "B"],
        output_names=["trans", "rot"],
        dynamic_axes={
            "A": {0: "batch"},
            "B": {0: "batch"},
            "trans": {0: "batch"},
            "rot": {0: "batch"},
        },
        dynamo=False,
        opset_version=opset_version,
    )
    log.info("Refiner exported to %s", output_path)


def export_refiner_encoder(refiner_model, output_path: str, opset_version: int = 17):
    wrapper = RefinerEncoderWrapper(refiner_model).cuda().eval()
    bs = 4
    A = torch.randn(bs, C_IN, *INPUT_RESIZE, device="cuda")
    B = torch.randn(bs, C_IN, *INPUT_RESIZE, device="cuda")

    torch.onnx.export(
        wrapper,
        (A, B),
        output_path,
        input_names=["A", "B"],
        output_names=["feats"],
        dynamic_axes={"A": {0: "batch"}, "B": {0: "batch"}, "feats": {0: "batch"}},
        dynamo=False,
        opset_version=opset_version,
    )
    log.info("Refiner encoder exported to %s", output_path)


def verify_onnx(onnx_path: str):
    import onnx
    import onnxruntime as ort

    model = onnx.load(onnx_path)
    onnx.checker.check_model(model)
    log.info("ONNX model check passed: %s", onnx_path)

    providers = ["CUDAExecutionProvider", "CPUExecutionProvider"]
    session = ort.InferenceSession(onnx_path, providers=providers)
    for inp in session.get_inputs():
        log.info("  input: %s shape=%s type=%s", inp.name, inp.shape, inp.type)
    for out in session.get_outputs():
        log.info("  output: %s shape=%s type=%s", out.name, out.shape, out.type)
    return session


def run_ort_verify(onnx_path: str, pytorch_model, wrapper_cls, device="cuda"):
    """Verify ONNX Runtime output matches PyTorch output."""
    import onnxruntime as ort

    providers = ["CUDAExecutionProvider", "CPUExecutionProvider"]
    session = ort.InferenceSession(onnx_path, providers=providers)

    wrapper = wrapper_cls(pytorch_model).to(device).eval()

    bs = 2
    A = torch.randn(bs, C_IN, *INPUT_RESIZE, device="cpu")
    B = torch.randn(bs, C_IN, *INPUT_RESIZE, device="cpu")

    with torch.no_grad():
        pt_out = wrapper(A.to(device), B.to(device))

    ort_inputs = {"A": A.numpy(), "B": B.numpy()}
    ort_out = session.run(None, ort_inputs)

    if isinstance(pt_out, tuple):
        for i, (pt, ort_o) in enumerate(zip(pt_out, ort_out)):
            diff = np.abs(pt.cpu().numpy() - ort_o).max()
            rel = diff / (np.abs(ort_o).max() + 1e-8)
            log.info("  output[%d]: max_diff=%.6f rel=%.6f", i, diff, rel)
    else:
        diff = np.abs(pt_out.cpu().numpy() - ort_out[0]).max()
        rel = diff / (np.abs(ort_out[0]).max() + 1e-8)
        log.info("  output: max_diff=%.6f rel=%.6f", diff, rel)
