import logging
import os
import sys
import time

import numpy as np

from .mesh_cache import MeshCache

logger = logging.getLogger(__name__)

_FP_PATH = os.path.join(os.path.dirname(os.path.dirname(__file__)), "vendor", "foundation_pose")
if _FP_PATH not in sys.path:
    sys.path.insert(0, _FP_PATH)


class Session:
    def __init__(self, mesh_data: dict, scorer, refiner, glctx,
                 min_n_views=40, inplane_step=60):
        from estimater import FoundationPose
        self.estimator = FoundationPose(
            model_pts=mesh_data["model_pts"],
            model_normals=mesh_data["model_normals"],
            symmetry_tfs=mesh_data["symmetry_tfs"],
            mesh=mesh_data["mesh"],
            scorer=scorer,
            refiner=refiner,
            glctx=glctx,
            min_n_views=min_n_views,
            inplane_step=inplane_step,
        )
        self.mesh_path = ""
        self.K = None
        self.pose_last = None
        self.bbox = mesh_data.get("bbox", None)
        self.created_at = time.time()
        self.last_activity = time.time()
        self.frame_count = 0


class SessionManager:
    def __init__(self, config: dict):
        self._sessions: dict[str, Session] = {}
        self._mesh_cache = MeshCache(
            mesh_root=config.get("mesh_root", "/data1/bodyai2/meshes"),
            max_size=config.get("mesh_cache_max", 10),
        )
        self._timeout = config.get("timeout", 300)
        self._scorer = None
        self._refiner = None
        self._glctx = None
        self._register_iterations = config.get("register_iterations", 10)
        self._track_iterations = config.get("track_iterations", 5)
        self._min_n_views = config.get("min_n_views", 40)
        self._inplane_step = config.get("inplane_step", 60)
        self._reregister_every = config.get("reregister_every", 0)

    def _lazy_init_models(self, config: dict):
        if self._scorer is not None:
            return
        from learning.training.predict_score import ScorePredictor
        from learning.training.predict_pose_refine import PoseRefinePredictor

        scorer_weights = os.path.expanduser(config["model"]["scorer_weights"])
        refiner_weights = os.path.expanduser(config["model"]["refiner_weights"])
        device = config["model"].get("device", "cuda")

        scorer_dir = scorer_weights
        refiner_dir = refiner_weights

        logger.info("loading scorer: %s", scorer_weights)
        self._scorer = ScorePredictor(weights_dir=scorer_dir)
        if scorer_weights and scorer_weights != "default":
            import torch
            ckpt_path = os.path.join(scorer_weights, "model_best.pth")
            ckpt = torch.load(ckpt_path, map_location=device, weights_only=True)
            self._scorer.model.load_state_dict(ckpt["model"])
        self._scorer.model.to(device).eval()

        logger.info("loading refiner: %s", refiner_weights)
        self._refiner = PoseRefinePredictor(weights_dir=refiner_dir)
        if refiner_weights and refiner_weights != "default":
            import torch
            ckpt_path = os.path.join(refiner_weights, "model_best.pth")
            ckpt = torch.load(ckpt_path, map_location=device, weights_only=True)
            if isinstance(ckpt, dict) and "model" in ckpt:
                self._refiner.model.load_state_dict(ckpt["model"])
            else:
                self._refiner.model.load_state_dict(ckpt)
        self._refiner.model.to(device).eval()

        backend = config.get("model", {}).get("backend", "pytorch")
        use_compile = config.get("model", {}).get("compile", False)
        use_fp16 = config.get("model", {}).get("static_fp16", False)
        num_streams = config.get("model", {}).get("concurrent_streams", 1)

        if backend == "trt":
            trt_dir = os.path.expanduser(config.get("model", {}).get("trt_onnx_dir", "/tmp/fp_onnx"))
            scorer_onnx = os.path.join(trt_dir, "scorer_encoder.onnx")
            refiner_enc_onnx = os.path.join(trt_dir, "refiner_encoder.onnx")
            if os.path.exists(scorer_onnx) and os.path.exists(refiner_enc_onnx):
                logger.info("enabling TRT backends...")
                self._scorer.set_trt_backend(scorer_onnx)
                self._refiner.set_trt_backend(refiner_enc_onnx)
                logger.info("TRT backends enabled")
            else:
                logger.warning("TRT ONNX files not found at %s; falling back to PyTorch", trt_dir)
                if use_compile:
                    import torch
                    logger.info("torch.compile scorer...")
                    self._scorer.model = torch.compile(self._scorer.model, mode="reduce-overhead")
                    logger.info("torch.compile refiner...")
                    self._refiner.model = torch.compile(self._refiner.model, mode="reduce-overhead")
                    logger.info("torch.compile done")
        elif use_compile:
            import torch
            logger.info("torch.compile scorer...")
            self._scorer.model = torch.compile(self._scorer.model, mode="reduce-overhead")
            logger.info("torch.compile refiner...")
            self._refiner.model = torch.compile(self._refiner.model, mode="reduce-overhead")
            logger.info("torch.compile done")

        if use_fp16 and backend != "trt":
            import torch
            logger.info("converting models to FP16...")
            self._scorer.model = self._scorer.model.half()
            self._refiner.model = self._refiner.model.half()
            logger.info("FP16 conversion done")

        logger.info("creating GL context...")
        import nvdiffrast.torch as dr
        self._glctx = dr.RasterizeCudaContext()

        if backend == "trt":
            self._warmup_trt()
            logger.info("TRT warmup done — service ready")

        logger.info("models loaded")

    def init_models(self, config: dict):
        self._lazy_init_models(config)

    def _warmup_trt(self):
        import torch

        C_IN = 6
        HW = (160, 160)

        logger.info("warming up TRT engines (verifying cached engines)...")

        A = torch.randn(64, C_IN, *HW, device="cuda")
        B = torch.randn(64, C_IN, *HW, device="cuda")
        self._scorer._trt_extract_feat(A, B)
        torch.cuda.synchronize()
        logger.info("  scorer OK")

        self._refiner._trt_encoder(A, B)
        torch.cuda.synchronize()
        logger.info("  refiner OK")

    def register(self, sid: str, mesh_path: str, rgb: np.ndarray,
                 depth: np.ndarray, mask: np.ndarray, K: np.ndarray,
                 config: dict, mesh_data: str = None) -> tuple[np.ndarray, list | None]:
        self._lazy_init_models(config)
        mesh_entry = self._mesh_cache.load(mesh_path, mesh_data=mesh_data)

        session = Session(mesh_entry, self._scorer, self._refiner, self._glctx,
                          min_n_views=self._min_n_views, inplane_step=self._inplane_step)
        session.mesh_path = mesh_path
        session.K = K

        pose = session.estimator.register(
            K, rgb, depth, mask.astype(bool), iteration=self._register_iterations
        )
        if pose is None:
            msg = f"register failed for session {sid} — no valid pose"
            logger.error(msg)
            raise RuntimeError(msg)

        logger.info("register success for %s (score=%.3f)", sid,
                     getattr(session.estimator, "registered_score", 0.0))
        session.pose_last = pose
        session.last_activity = time.time()
        self._sessions[sid] = session
        return pose, session.bbox

    def track_one(self, sid: str, rgb: np.ndarray, depth: np.ndarray,
                  K: np.ndarray, init_pose: np.ndarray = None) -> np.ndarray:
        session = self._get_session(sid)
        if session.K is None:
            raise RuntimeError("session not registered yet")

        if init_pose is not None:
            import torch
            tf_to_center = session.estimator.get_tf_to_centered_mesh()
            init_np = np.asarray(init_pose, dtype=np.float64).reshape(4,4)
            tf_to_center_np = tf_to_center.data.cpu().numpy().reshape(4,4) if hasattr(tf_to_center, "data") else np.asarray(tf_to_center).reshape(4,4)
            centered_init = init_np @ tf_to_center_np
            session.estimator.pose_last = torch.as_tensor(centered_init, device="cuda", dtype=torch.float)
            session.pose_last = init_pose

        pose = session.estimator.track_one(
            rgb, depth, K if K is not None else session.K,
            iteration=self._track_iterations
        )
        session.pose_last = pose
        session.last_activity = time.time()
        return pose

    def track_seq(self, sid: str, rgb: np.ndarray, depth: np.ndarray,
                  K: np.ndarray, mask: np.ndarray = None) -> dict:
        session = self._get_session(sid)
        session.frame_count += 1

        # Periodic re-registration safety net
        if self._reregister_every > 0 and mask is not None and mask.any() \
                and session.frame_count % self._reregister_every == 0 \
                and session.frame_count > 0:
            pose = session.estimator.register(
                K=K if K is not None else session.K,
                rgb=rgb, depth=depth,
                ob_mask=mask.astype(bool),
                iteration=self._register_iterations
            )
            session.pose_last = pose
            session.last_activity = time.time()
            return {"pose": pose, "lost": False,
                    "reason": "periodic_reregister", "quality": {}}

        pose, quality, reason = session.estimator.track_seq(
            rgb=rgb, depth=depth,
            K=K if K is not None else session.K,
            iteration=self._track_iterations,
            mask=mask,
            rereg_iteration=self._register_iterations
        )
        lost = reason is not None and reason != ""
        session.pose_last = pose
        session.last_activity = time.time()
        return {"pose": pose, "lost": lost,
                "reason": reason or "", "quality": quality or {}}

    def reset(self, sid: str):
        if sid in self._sessions:
            del self._sessions[sid]
            logger.info("session reset: %s", sid)

    def preload_mesh(self, mesh_path: str, mesh_data: str = None):
        self._mesh_cache.load(mesh_path, mesh_data=mesh_data)
        logger.info("mesh preloaded: %s", mesh_path)

    def cleanup_expired(self):
        now = time.time()
        expired = [sid for sid, s in self._sessions.items()
                   if now - s.last_activity > self._timeout]
        for sid in expired:
            del self._sessions[sid]
            logger.info("session expired: %s", sid)
        return len(expired)

    def _get_session(self, sid: str) -> Session:
        if sid not in self._sessions:
            raise RuntimeError(f"session not found: {sid}")
        return self._sessions[sid]
