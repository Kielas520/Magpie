#!/usr/bin/env python3
"""FP inference benchmark — compare PyTorch vs ONNX Runtime vs TensorRT."""

import argparse
import logging
import os
import sys
import time
from typing import Optional

import numpy as np
import torch

_THIS_DIR = os.path.dirname(os.path.realpath(__file__))
_PROJECT_ROOT = os.path.dirname(os.path.dirname(_THIS_DIR))
sys.path.insert(0, os.path.join(_PROJECT_ROOT, "src", "vendor", "foundation_pose"))

log = logging.getLogger("fp_benchmark")
INPUT_RESIZE = (160, 160)
C_IN = 6
EMBED_DIM = 512


def warmup_gpu():
    x = torch.randn(128, C_IN, *INPUT_RESIZE, device="cuda")
    _ = x + x
    torch.cuda.synchronize()


def load_models(device="cuda", scorer_weights=None, refiner_weights=None):
    from learning.training.predict_score import ScorePredictor
    from learning.training.predict_pose_refine import PoseRefinePredictor

    scorer = ScorePredictor(weights_dir=scorer_weights)
    refiner = PoseRefinePredictor(weights_dir=refiner_weights)
    scorer.model.to(device).eval()
    refiner.model.to(device).eval()
    return scorer.model, refiner.model


def benchmark_scorer_extract_feat(model, batch_sizes, warmup=5, iters=50):
    from learning.training.export_onnx import ScorerExtractFeatWrapper

    wrapper = ScorerExtractFeatWrapper(model).cuda().eval()

    results = {}
    for bs in batch_sizes:
        A = torch.randn(bs, C_IN, *INPUT_RESIZE, device="cuda")
        B = torch.randn(bs, C_IN, *INPUT_RESIZE, device="cuda")

        for _ in range(warmup):
            with torch.inference_mode(), torch.cuda.amp.autocast(enabled=True):
                _ = wrapper(A, B)
        torch.cuda.synchronize()

        start = time.perf_counter()
        for _ in range(iters):
            with torch.inference_mode(), torch.cuda.amp.autocast(enabled=True):
                _ = wrapper(A, B)
        torch.cuda.synchronize()
        elapsed = time.perf_counter() - start

        results[bs] = {
            "time_ms": (elapsed / iters) * 1000,
            "samples_per_sec": bs * iters / elapsed,
        }
        log.info("Scorer PT  bs=%4d  %.3f ms  %.1f samp/s", bs, results[bs]["time_ms"], results[bs]["samples_per_sec"])
    return results


def benchmark_refiner(model, batch_sizes, warmup=5, iters=50):
    from learning.training.export_onnx import RefineNetWrapper

    wrapper = RefineNetWrapper(model).cuda().eval()

    results = {}
    for bs in batch_sizes:
        A = torch.randn(bs, C_IN, *INPUT_RESIZE, device="cuda")
        B = torch.randn(bs, C_IN, *INPUT_RESIZE, device="cuda")

        for _ in range(warmup):
            with torch.inference_mode(), torch.cuda.amp.autocast(enabled=True):
                _ = wrapper(A, B)
        torch.cuda.synchronize()

        start = time.perf_counter()
        for _ in range(iters):
            with torch.inference_mode(), torch.cuda.amp.autocast(enabled=True):
                _ = wrapper(A, B)
        torch.cuda.synchronize()
        elapsed = time.perf_counter() - start

        results[bs] = {
            "time_ms": (elapsed / iters) * 1000,
            "samples_per_sec": bs * iters / elapsed,
        }
        log.info("Refiner PT bs=%4d  %.3f ms  %.1f samp/s", bs, results[bs]["time_ms"], results[bs]["samples_per_sec"])
    return results


def benchmark_ort_scorer(onnx_path: str, batch_sizes, warmup=5, iters=50, device_id=0):
    from learning.training.ort_inference import ORTScorerBackbone

    ort_model = ORTScorerBackbone(onnx_path, device_id=device_id)

    results = {}
    for bs in batch_sizes:
        A = torch.randn(bs, C_IN, *INPUT_RESIZE, device="cuda")
        B = torch.randn(bs, C_IN, *INPUT_RESIZE, device="cuda")

        for _ in range(warmup):
            _ = ort_model(A, B)
        torch.cuda.synchronize()

        start = time.perf_counter()
        for _ in range(iters):
            _ = ort_model(A, B)
        torch.cuda.synchronize()
        elapsed = time.perf_counter() - start

        results[bs] = {
            "time_ms": (elapsed / iters) * 1000,
            "samples_per_sec": bs * iters / elapsed,
        }
        log.info("Scorer ORT bs=%4d  %.3f ms  %.1f samp/s", bs, results[bs]["time_ms"], results[bs]["samples_per_sec"])
    return results


def benchmark_ort_refiner(onnx_path: str, batch_sizes, warmup=5, iters=50, device_id=0):
    from learning.training.ort_inference import ORTRefinerBackbone

    ort_model = ORTRefinerBackbone(onnx_path, device_id=device_id)

    results = {}
    for bs in batch_sizes:
        A = torch.randn(bs, C_IN, *INPUT_RESIZE, device="cuda")
        B = torch.randn(bs, C_IN, *INPUT_RESIZE, device="cuda")

        for _ in range(warmup):
            _ = ort_model(A, B)
        torch.cuda.synchronize()

        start = time.perf_counter()
        for _ in range(iters):
            _ = ort_model(A, B)
        torch.cuda.synchronize()
        elapsed = time.perf_counter() - start

        results[bs] = {
            "time_ms": (elapsed / iters) * 1000,
            "samples_per_sec": bs * iters / elapsed,
        }
        log.info("Refiner ORT bs=%4d  %.3f ms  %.1f samp/s", bs, results[bs]["time_ms"], results[bs]["samples_per_sec"])
    return results


def print_comparison(name, bs_list, pt_results, ort_results):
    print(f"\n{'='*70}")
    print(f"  {name}")
    print(f"{'='*70}")
    print(f"{'Batch':>6}  {'PT(ms)':>8}  {'ORT(ms)':>8}  {'Speedup':>8}  {'ORT samp/s':>12}  {'PT samp/s':>12}")
    print(f"{'-'*70}")
    for bs in bs_list:
        pt_ms = pt_results[bs]["time_ms"]
        ort_ms = ort_results[bs]["time_ms"]
        speedup = pt_ms / ort_ms if ort_ms > 0 else float("nan")
        print(f"{bs:>6}  {pt_ms:>8.2f}  {ort_ms:>8.2f}  {speedup:>7.2f}x  {ort_results[bs]['samples_per_sec']:>12.1f}  {pt_results[bs]['samples_per_sec']:>12.1f}")


def main():
    parser = argparse.ArgumentParser(description="FP inference benchmark")
    parser.add_argument("--onnx-scorer", type=str, default="", help="ONNX scorer path")
    parser.add_argument("--onnx-refiner", type=str, default="", help="ONNX refiner path")
    parser.add_argument("--device", type=str, default="cuda")
    parser.add_argument("--warmup", type=int, default=10)
    parser.add_argument("--iters", type=int, default=100)
    parser.add_argument("--export-dir", type=str, default="/tmp/fp_onnx")
    parser.add_argument("--export-only", action="store_true")
    parser.add_argument("--verify-only", action="store_true")
    parser.add_argument("--scorer-weights", type=str, default="", help="Scorer weights directory")
    parser.add_argument("--refiner-weights", type=str, default="", help="Refiner weights directory")
    args = parser.parse_args()

    logging.basicConfig(level=logging.INFO, format="%(asctime)s [%(levelname)s] %(message)s")

    os.makedirs(args.export_dir, exist_ok=True)
    scorer_onnx = os.path.join(args.export_dir, "scorer_extract_feat.onnx")
    refiner_onnx = os.path.join(args.export_dir, "refiner.onnx")
    refiner_enc_onnx = os.path.join(args.export_dir, "refiner_encoder.onnx")

    warmup_gpu()
    scorer_pt, refiner_pt = load_models(
        args.device,
        scorer_weights=args.scorer_weights or None,
        refiner_weights=args.refiner_weights or None,
    )
    log.info("Models loaded")

    from learning.training.export_onnx import (
        export_scorer_extract_feat,
        export_refiner,
        export_refiner_encoder,
        verify_onnx,
        run_ort_verify,
        ScorerExtractFeatWrapper,
        RefineNetWrapper,
        RefinerEncoderWrapper,
    )

    # -- Export --
    if not os.path.exists(scorer_onnx) or args.export_only:
        log.info("Exporting scorer extract_feat...")
        export_scorer_extract_feat(scorer_pt, scorer_onnx)
        verify_onnx(scorer_onnx)
        run_ort_verify(scorer_onnx, scorer_pt, ScorerExtractFeatWrapper)

    if not os.path.exists(refiner_onnx) or args.export_only:
        log.info("Exporting refiner...")
        export_refiner(refiner_pt, refiner_onnx)
        verify_onnx(refiner_onnx)
        log.info("Refiner full ONNX exported (CUDA EP may crash; use refiner_encoder for TRT)")

    if not os.path.exists(refiner_enc_onnx) or args.export_only:
        log.info("Exporting refiner encoder (TRT-compatible)...")
        export_refiner_encoder(refiner_pt, refiner_enc_onnx)
        verify_onnx(refiner_enc_onnx)
        try:
            run_ort_verify(refiner_enc_onnx, refiner_pt, RefinerEncoderWrapper)
        except Exception:
            log.warning("Refiner encoder ORT verify failed (expected on CUDA EP); checking ONNX only")

    if args.export_only:
        log.info("Export done. ONNX files in %s", args.export_dir)
        return

    if args.verify_only:
        log.info("Verifying...")
        run_ort_verify(scorer_onnx, scorer_pt, ScorerExtractFeatWrapper)
        run_ort_verify(refiner_onnx, refiner_pt, RefineNetWrapper)
        return

    # -- Benchmark --
    batch_sizes = [1, 4, 16, 64, 256, 1024]

    log.info("=== Scorer PyTorch ===")
    pt_scorer = benchmark_scorer_extract_feat(scorer_pt, batch_sizes, warmup=args.warmup, iters=args.iters)

    log.info("=== Refiner PyTorch ===")
    pt_refiner = benchmark_refiner(refiner_pt, batch_sizes, warmup=args.warmup, iters=args.iters)

    if os.path.exists(scorer_onnx):
        log.info("=== Scorer ORT ===")
        ort_scorer = benchmark_ort_scorer(scorer_onnx, batch_sizes, warmup=args.warmup, iters=args.iters)
        print_comparison("Scorer extract_feat", batch_sizes, pt_scorer, ort_scorer)

    if os.path.exists(refiner_onnx):
        log.info("=== Refiner ORT ===")
        ort_refiner = benchmark_ort_refiner(refiner_onnx, batch_sizes, warmup=args.warmup, iters=args.iters)
        print_comparison("Refiner", batch_sizes, pt_refiner, ort_refiner)


if __name__ == "__main__":
    main()
