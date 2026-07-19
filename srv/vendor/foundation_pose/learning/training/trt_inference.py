import logging
import os
import sys

import torch

code_dir = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, f"{code_dir}/../../")

log = logging.getLogger(__name__)

TRT_LOGGER = None


def _trt_logger():
    global TRT_LOGGER
    if TRT_LOGGER is None:
        import tensorrt as trt
        TRT_LOGGER = trt.Logger(trt.Logger.WARNING)
    return TRT_LOGGER


def _load_or_build_engine(onnx_path: str, engine_path: str, fp16: bool = True):
    import tensorrt as trt

    if os.path.exists(engine_path):
        log.info("loading cached TRT engine: %s (%.1f MB)",
                 os.path.basename(engine_path),
                 os.path.getsize(engine_path) / 1024 ** 2)
        with open(engine_path, "rb") as f:
            runtime = trt.Runtime(_trt_logger())
            return runtime.deserialize_cuda_engine(f.read())

    log.info("building TRT engine from %s (this may take 5-10 min)...",
             os.path.basename(onnx_path))

    builder = trt.Builder(_trt_logger())
    network = builder.create_network(
        1 << int(trt.NetworkDefinitionCreationFlag.EXPLICIT_BATCH)
    )
    config = builder.create_builder_config()
    config.set_memory_pool_limit(trt.MemoryPoolType.WORKSPACE, 2 * 1024 ** 3)

    if fp16:
        config.set_flag(trt.BuilderFlag.FP16)

    profile = builder.create_optimization_profile()
    profile.set_shape("A", (1, 6, 160, 160), (64, 6, 160, 160), (2048, 6, 160, 160))
    profile.set_shape("B", (1, 6, 160, 160), (64, 6, 160, 160), (2048, 6, 160, 160))
    config.add_optimization_profile(profile)

    parser = trt.OnnxParser(network, _trt_logger())
    with open(onnx_path, "rb") as f:
        if not parser.parse(f.read()):
            for i in range(parser.num_errors):
                log.error("ONNX parse error: %s", parser.get_error(i))
            raise RuntimeError(f"ONNX parsing failed for {onnx_path}")

    serialized = builder.build_serialized_network(network, config)
    if serialized is None:
        raise RuntimeError(f"TRT engine build returned None for {onnx_path}")

    engine_bytes = serialized if isinstance(serialized, bytes) else bytes(serialized)

    os.makedirs(os.path.dirname(engine_path), exist_ok=True)
    with open(engine_path, "wb") as f:
        f.write(engine_bytes)
    log.info("TRT engine saved: %s (%.1f MB)",
             os.path.basename(engine_path),
             len(engine_bytes) / 1024 ** 2)

    runtime = trt.Runtime(_trt_logger())
    return runtime.deserialize_cuda_engine(engine_bytes)


class _NativeTRTInference:
    def __init__(self, engine):
        import tensorrt as trt

        self._engine = engine
        self._context = engine.create_execution_context()

        self._input_names = []
        self._output_names = []
        for i in range(engine.num_io_tensors):
            name = engine.get_tensor_name(i)
            if engine.get_tensor_mode(name) == trt.TensorIOMode.INPUT:
                self._input_names.append(name)
            else:
                self._output_names.append(name)

    def _infer(self, A: torch.Tensor, B: torch.Tensor):
        inp_names = sorted(self._input_names) if self._input_names[0] != "A" else self._input_names

        self._context.set_input_shape(inp_names[0], tuple(A.shape))
        self._context.set_input_shape(inp_names[1], tuple(B.shape))

        out_name = self._output_names[0]
        out_shape = tuple(self._context.get_tensor_shape(out_name))
        out_tensor = torch.empty(out_shape, dtype=torch.float32, device="cuda")

        self._context.set_tensor_address(inp_names[0], A.data_ptr())
        self._context.set_tensor_address(inp_names[1], B.data_ptr())
        self._context.set_tensor_address(out_name, out_tensor.data_ptr())

        stream = torch.cuda.current_stream()
        self._context.execute_async_v3(stream.cuda_stream)
        stream.synchronize()

        return out_tensor


class TRTScorerBackbone:
    def __init__(self, onnx_path: str, device_id: int = 0):
        engine = _load_or_build_engine(
            onnx_path,
            onnx_path.replace(".onnx", ".engine"),
            fp16=True,
        )
        self._inference = _NativeTRTInference(engine)
        self._device = f"cuda:{device_id}" if device_id >= 0 else "cpu"

    def __call__(self, A: torch.Tensor, B: torch.Tensor) -> torch.Tensor:
        return self._inference._infer(A.contiguous(), B.contiguous())


class TRTRefinerBackbone:
    def __init__(self, onnx_path: str, device_id: int = 0):
        engine = _load_or_build_engine(
            onnx_path,
            onnx_path.replace(".onnx", ".engine"),
            fp16=True,
        )
        self._inference = _NativeTRTInference(engine)
        self._device = f"cuda:{device_id}" if device_id >= 0 else "cpu"

    def __call__(self, A: torch.Tensor, B: torch.Tensor) -> torch.Tensor:
        return self._inference._infer(A.contiguous(), B.contiguous())
