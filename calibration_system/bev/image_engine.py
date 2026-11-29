"""Strict, opt-in TensorRT image encoder. Importing the loader is stdlib-only.

``from .image_engine import ImageEncoder`` lazily supplies a torch.nn.Module.
Construct it only after frozen checkpoint validation/device placement, replace
image_backbone with it and image_neck with Identity, and remove the old layout
hook. No backend/config selection or dependency installation occurs here.
"""
import hashlib
import json
from pathlib import Path
import threading

CHECKPOINT_SHA256 = '3103e01c9d4173ac8d1959ffe8a4cb6523b63210fe80f8d25de715b64352297d'
INPUT_SHAPE = (1, 3, 1216, 1952)
OUTPUT_SHAPES = ((1, 256, 304, 488), (1, 256, 152, 244), (1, 256, 76, 122))
FIXTURES = {'00000', '00200', '04673', '05073', '08385'}
WALKING = {2, 57, 115, 171, 228, 283, 338, 397}


def _unique_object(pairs):
    value = {}
    for key, item in pairs:
        if key in value:
            raise ValueError('duplicate manifest/report key: ' + key)
        value[key] = item
    return value


def _read_json(path):
    with Path(path).open('rb') as stream:
        raw = stream.read(4 * 1024**2 + 1)
    if len(raw) > 4 * 1024**2:
        raise ValueError('engine manifest/report exceeds byte limit')
    value = json.loads(raw, object_pairs_hook=_unique_object)
    if not isinstance(value, dict):
        raise ValueError('engine manifest/report must be an object')
    return value


def _hash(path):
    path = Path(path)
    if not path.is_file() or path.is_symlink() or not 0 < path.stat().st_size <= 2 * 1024**3:
        raise ValueError('engine artifact must be a bounded regular file')
    digest = hashlib.sha256()
    with path.open('rb') as stream:
        for chunk in iter(lambda: stream.read(8 * 1024**2), b''):
            digest.update(chunk)
    return digest.hexdigest()


def _artifact(root, relative):
    if not isinstance(relative, str) or not relative or Path(relative).is_absolute() or '..' in Path(relative).parts:
        raise ValueError('engine artifact path must be relative to artifact_root')
    path = root / relative
    if path.is_symlink() or not path.resolve(strict=True).is_relative_to(root):
        raise ValueError('engine artifact escapes artifact_root')
    return path


def load_manifest(path, *, checkpoint_path, artifact_root=None):
    """Validate all hashes and five-fixture/eight-walk gates without CUDA/imports.

    ONNX bytes are hashed for provenance; the ONNX Python package is not needed.
    ``artifact_root`` defaults to the repository and can be explicit in tests or
    packaged deployments. Report paths and engine paths stay inside that root.
    """
    root = Path(artifact_root or Path(__file__).resolve().parents[2]).resolve(strict=True)
    path = Path(path)
    if path.is_symlink() or not path.resolve(strict=True).is_relative_to(root):
        raise ValueError('engine manifest escapes artifact_root')
    m = _read_json(path)
    if m.get('schema') != 'agps-bev-image-encoder-trt' or type(m.get('version')) is not int or m['version'] != 1:
        raise ValueError('unsupported image engine manifest')
    if (m.get('precision') != 'fp32' or m.get('tf32') is not False
            or m.get('strongly_typed') is not True or type(m.get('builder_flags')) is not int or m['builder_flags'] != 0):
        raise ValueError('image engine must be strongly typed FP32 with TF32 disabled')
    if m.get('checkpoint_sha256') != CHECKPOINT_SHA256 or _hash(checkpoint_path) != CHECKPOINT_SHA256:
        raise ValueError('frozen checkpoint hash mismatch')
    expected_input = dict(name='images', shape=list(INPUT_SHAPE), dtype='float32', format='linear')
    expected_outputs = [dict(name=f'fpn{i}', shape=list(shape), dtype='float32', format='linear') for i, shape in enumerate(OUTPUT_SHAPES)]
    if m.get('input') != expected_input or m.get('outputs') != expected_outputs:
        raise ValueError('image engine fixed IO contract mismatch')
    for tensor in [m['input'], *m['outputs']]:
        if any(type(v) is not int for v in tensor['shape']):
            raise ValueError('image engine shape must contain integer dimensions')
    hardware = m.get('hardware', {})
    if (hardware.get('name') != 'NVIDIA Thor' or hardware.get('compute_capability') != [11, 0]
            or any(type(v) is not int for v in hardware['compute_capability'])
            or not isinstance(m.get('tensorrt_version'), str) or not m['tensorrt_version']):
        raise ValueError('image engine hardware/TensorRT identity missing')
    resolved = {}
    for kind in ('onnx', 'engine'):
        ref = m.get(kind, {})
        source = _artifact(root, ref.get('path'))
        if _hash(source) != ref.get('sha256'):
            raise ValueError(kind + ' hash mismatch')
        resolved[kind] = str(source)
    regressions = m.get('regressions', [])
    if not isinstance(regressions, list) or len(regressions) != 2 or {r.get('kind') for r in regressions} != {'original_fixtures', 'walking_adjustment'}:
        raise ValueError('both fixture and walking regression reports required')
    for ref in regressions:
        report_path = _artifact(root, ref.get('path'))
        if _hash(report_path) != ref.get('sha256'):
            raise ValueError('regression report hash mismatch')
        report = _read_json(report_path)
        if (report.get('completed') is not True or report.get('accepted') is not True
                or report.get('precision') != 'fp32' or report.get('tf32') is not False
                or report.get('atol') != .002 or report.get('rtol') != .0002
                or report.get('exact_label_order_required') is not True
                or report.get('engine_sha256') != m['engine']['sha256']
                or report.get('checkpoint_sha256') != CHECKPOINT_SHA256):
            raise ValueError('image engine regression did not pass original contract')
        if ref['kind'] == 'original_fixtures':
            rows = report.get('fixtures', [])
            if len(rows) != 5 or {r.get('frame') for r in rows} != FIXTURES or not all(r.get('engine_passed') is True and r.get('original_passed') is True for r in rows):
                raise ValueError('all five original fixtures must pass')
        else:
            rows = report.get('records', [])
            if len(rows) != 8 or {r.get('sequence') for r in rows} != WALKING or not all(r.get('engine_passed') is True for r in rows):
                raise ValueError('all eight adjustment pairs must pass')
    return dict(m, resolved_files=resolved, manifest_sha256=_hash(path))


def check_runtime_identity(manifest, *, tensorrt_version, device_name, compute_capability):
    if (tensorrt_version != manifest['tensorrt_version']
            or device_name != manifest['hardware']['name']
            or list(compute_capability) != manifest['hardware']['compute_capability']):
        raise ValueError('image engine TensorRT version/hardware mismatch')


def __getattr__(name):
    if name != 'ImageEncoder':
        raise AttributeError(name)
    import torch

    class ImageEncoder(torch.nn.Module):
        """Fixed FP32 GPU image encoder; fresh output tensors on every forward.

        One context serializes launches. Different caller streams synchronize
        the preceding context completion before reuse. No precision fallback.
        """
        def __init__(self, manifest_path, *, checkpoint_path, device='cuda:0', artifact_root=None):
            super().__init__()
            m = load_manifest(manifest_path, checkpoint_path=checkpoint_path, artifact_root=artifact_root)
            import tensorrt as trt
            self.device = torch.device(device)
            if self.device.type != 'cuda':
                raise ValueError('TensorRT image encoder requires a CUDA device')
            if self.device.index is None:
                self.device = torch.device('cuda', torch.cuda.current_device())
            check_runtime_identity(m, tensorrt_version=trt.__version__,
                                   device_name=torch.cuda.get_device_name(self.device),
                                   compute_capability=torch.cuda.get_device_capability(self.device))
            self.manifest = m
            self.provenance = dict(engine_sha256=m['engine']['sha256'], onnx_sha256=m['onnx']['sha256'],
                                   checkpoint_sha256=CHECKPOINT_SHA256, manifest_sha256=m['manifest_sha256'],
                                   tensorrt=trt.__version__, precision='fp32', tf32=False)
            self._lock, self._event, self._stream, self._input = threading.Lock(), None, None, None
            self._closed = False
            self._logger = trt.Logger(trt.Logger.WARNING)
            self._runtime = trt.Runtime(self._logger)
            payload = Path(m['resolved_files']['engine']).read_bytes()
            if hashlib.sha256(payload).hexdigest() != m['engine']['sha256']:
                raise ValueError('engine changed before deserialization')
            with torch.cuda.device(self.device):
                self._engine = self._runtime.deserialize_cuda_engine(payload)
                if self._engine is None:
                    raise RuntimeError('image engine deserialization failed')
                self._context = self._engine.create_execution_context()
                if self._context is None:
                    raise RuntimeError('image engine context allocation failed')
            expected = {'images': INPUT_SHAPE, **{f'fpn{i}': s for i, s in enumerate(OUTPUT_SHAPES)}}
            if self._engine.num_io_tensors != 4:
                raise ValueError('image engine must expose one input and three outputs')
            for i in range(4):
                tensor = self._engine.get_tensor_name(i)
                if (tensor not in expected or tuple(self._engine.get_tensor_shape(tensor)) != expected[tensor]
                        or self._engine.get_tensor_dtype(tensor) != trt.float32
                        or self._engine.get_tensor_format(tensor) != trt.TensorFormat.LINEAR
                        or self._engine.get_tensor_location(tensor) != trt.TensorLocation.DEVICE
                        or self._engine.get_tensor_mode(tensor) != (trt.TensorIOMode.INPUT if tensor == 'images' else trt.TensorIOMode.OUTPUT)):
                    raise ValueError('serialized image engine IO contract mismatch')
            self.eval()

        def forward(self, images):
            if tuple(images.shape) != INPUT_SHAPE or images.dtype != torch.float32 or images.device != self.device:
                raise ValueError('image encoder needs fixed1x3x1216x1952 FP32 on its CUDA device')
            with self._lock, torch.cuda.device(self.device):
                if self._closed:
                    raise RuntimeError('image encoder is closed')
                stream = torch.cuda.current_stream(self.device)
                if self._event is not None and self._stream != stream.cuda_stream:
                    self._event.synchronize()
                self._input = images.contiguous()
                self._input.record_stream(stream)
                outputs = tuple(torch.empty(shape, dtype=torch.float32, device=self.device) for shape in OUTPUT_SHAPES)
                self._context.set_tensor_address('images', self._input.data_ptr())
                for i, output in enumerate(outputs):
                    self._context.set_tensor_address(f'fpn{i}', output.data_ptr())
                if not self._context.execute_async_v3(stream.cuda_stream):
                    raise RuntimeError('image encoder execution failed')
                self._event = torch.cuda.Event()
                self._event.record(stream)
                self._stream = stream.cuda_stream
                return outputs

        def close(self):
            with self._lock:
                if self._closed:
                    return
                if self._event is not None:
                    self._event.synchronize()
                self._closed = True
                self._input = self._event = self._context = self._engine = self._runtime = None

        def __del__(self):
            try:
                self.close()
            except Exception:
                pass  # Best effort during partial construction/interpreter shutdown.

    ImageEncoder.__module__ = __name__
    ImageEncoder.__qualname__ = name
    globals()[name] = ImageEncoder
    return ImageEncoder
