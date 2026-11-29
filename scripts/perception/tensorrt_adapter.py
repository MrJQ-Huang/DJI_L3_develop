"""Process-local TensorRT 10 export adapter; no production backend changes.

Imports are lazy so CPU orchestration/help never constructs a CUDA runtime.
TensorRT precision flags select compute kernels; I/O types need explicit control.
https://docs.nvidia.com/deeplearning/tensorrt/10.x.x/inference-library/precision-control.html
"""
from contextlib import contextmanager
import json
from pathlib import Path


def engine_bindings(engine):
    import tensorrt as trt
    return [dict(name=engine.get_tensor_name(i),
                 mode=str(engine.get_tensor_mode(engine.get_tensor_name(i))),
                 dtype=str(trt.nptype(engine.get_tensor_dtype(engine.get_tensor_name(i))).__name__),
                 shape=list(engine.get_tensor_shape(engine.get_tensor_name(i))))
            for i in range(engine.num_io_tensors)]


def inspect_engine(path):
    import tensorrt as trt
    with Path(path).open("rb") as stream:
        length = int.from_bytes(stream.read(4), "little")
        json.loads(stream.read(length))  # require the Ultralytics metadata envelope
        payload = stream.read()
    with trt.Runtime(trt.Logger(trt.Logger.WARNING)) as runtime:
        engine = runtime.deserialize_cuda_engine(payload)
        if engine is None:
            raise RuntimeError("Exported engine could not be deserialized")
        return engine_bindings(engine)


def onnx_to_fp16_engine(onnx_file, engine_file=None, workspace=None, half=False,
                       int8=False, dynamic=False, shape=(1, 3, 640, 640), dla=None,
                       dataset=None, metadata=None, verbose=False, prefix=""):
    import tensorrt as trt
    if int(trt.__version__.split(".")[0]) != 10:
        raise ValueError(f"This isolated FP16 adapter supports TensorRT 10 only, found {trt.__version__}")
    if not half or int8 or dynamic or dla is not None:
        raise ValueError("FP16 I/O adapter requires static FP16 GPU export without INT8/DLA")
    logger = trt.Logger(trt.Logger.INFO)
    builder = trt.Builder(logger)
    # Weak typing is supported by this pinned 10.16 stack. It permits FP16
    # I/O and mixed internal precision without rewriting checkpoint/ONNX weights.
    network = builder.create_network(0)
    config = builder.create_builder_config()
    config.set_memory_pool_limit(trt.MemoryPoolType.WORKSPACE, int((workspace or 4) * (1 << 30)))
    config.set_flag(trt.BuilderFlag.FP16)
    config.profiling_verbosity = trt.ProfilingVerbosity.DETAILED
    parser = trt.OnnxParser(network, logger)
    if not parser.parse_from_file(str(onnx_file)):
        raise RuntimeError("ONNX parse failed: " + "; ".join(str(parser.get_error(i)) for i in range(parser.num_errors)))
    for index in range(network.num_inputs):
        tensor = network.get_input(index)
        if list(tensor.shape) != list(shape):
            raise ValueError(f"ONNX input shape differs from export request: {tensor.shape} vs {shape}")
        tensor.dtype = trt.float16
    for index in range(network.num_outputs):
        network.get_output(index).dtype = trt.float16
    payload = builder.build_serialized_network(network, config)
    if payload is None:
        raise RuntimeError("TensorRT FP16 build returned no engine")
    engine_file = Path(engine_file or Path(onnx_file).with_suffix(".engine"))
    encoded = json.dumps(metadata or {}).encode("utf-8")
    with engine_file.open("xb") as stream:
        stream.write(len(encoded).to_bytes(4, "little"))
        stream.write(encoded)
        stream.write(bytes(payload))


@contextmanager
def fp16_export_adapter():
    # Ultralytics imported this helper into its exporter module. Replace only
    # that module's reference, in this disposable process, and restore on error.
    import ultralytics.engine.exporter as exporter
    original = exporter.onnx2engine
    exporter.onnx2engine = onnx_to_fp16_engine
    try:
        yield
    finally:
        exporter.onnx2engine = original
