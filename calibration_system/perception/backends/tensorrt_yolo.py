"""Explicit, manifest-backed TensorRT routes using production YOLO semantics.

Select ``calibration_system.perception.backends.tensorrt_yolo:TensorRTYoloBackend``
and keep ``config.model`` set to the original local .pt checkpoint. The separate
``config.tensorrt_manifest`` names a JSON document with this minimum schema::

    {"schema": 1, "model_sha256": "<64 hex digits>", "engines": [
        {"batch": 1, "path": "model.engine", "sha256": "<64 hex digits>",
         "input_shape": [1, 3, 608, 960], "dtype": "float16"}
    ], "evidence": {"comparison": "..."}}

Engine paths may be absolute or relative to the manifest. Evidence fields belong
to the qualifying caller; this adapter neither approves nor activates engines.
Construction performs only file/metadata work. Ultralytics and CUDA stay lazy.
The owning worker serializes prediction/settings; this adapter is not thread-safe.
"""
import hashlib
import json
import os
from pathlib import Path
import re

from .yolo import YoloBackend


INPUT_SHAPE = (3, 608, 960)
MAX_BATCH = 10  # Same bound as the worker's camera batch size.


def _sha256(value, label):
    if not isinstance(value, str) or re.fullmatch(r"[0-9a-fA-F]{64}", value) is None:
        raise ValueError(f"{label} must be a SHA256 hex digest")
    return value.lower()


def _verify_file(path, expected, suffix, label):
    if path.suffix.lower() != suffix or not path.is_file() or path.stat().st_size == 0:
        raise FileNotFoundError(f"{label} requires a nonempty local {suffix} file: {path}")
    with path.open("rb") as stream:
        actual = hashlib.file_digest(stream, "sha256").hexdigest()
    if actual != expected:
        raise ValueError(f"{label} SHA256 mismatch: {path}")


def _rectangle_matches(height, width):
    """Compare production stride32 auto-letterbox with fixed608x960 letterbox.

    Matching resized dimensions and padding produce identical OpenCV pixels.
    The entire batch must also share the same original shape (checked by caller).
    """
    ratio = min(960 / height, 960 / width)
    resized = (round(width * ratio), round(height * ratio))
    padding = ((960 - resized[0]) % 32, (960 - resized[1]) % 32)
    if (resized[1] + padding[1], resized[0] + padding[0]) != INPUT_SHAPE[1:]:
        return False
    fixed_ratio = min(608 / height, 960 / width)
    fixed = (round(width * fixed_ratio), round(height * fixed_ratio))
    return fixed == resized and (960 - fixed[0], 608 - fixed[1]) == padding


class TensorRTYoloBackend(YoloBackend):
    """Bounded per-batch model cache with shared tracking/settings/context state."""

    def __init__(self, config, *, model_factory=None):
        super().__init__(config, model_factory=model_factory)
        manifest_path = config.get("tensorrt_manifest")
        if not isinstance(manifest_path, (str, os.PathLike)) or not str(manifest_path):
            raise ValueError("tensorrt_manifest must name a prepared local manifest")
        self._manifest_path = Path(manifest_path).expanduser().resolve(strict=True)
        manifest = json.loads(self._manifest_path.read_text(encoding="utf-8"))
        if not isinstance(manifest, dict) or type(manifest.get("schema")) is not int or manifest["schema"] != 1:
            raise ValueError("TensorRT manifest requires schema: 1")
        self._model_sha256 = _sha256(manifest.get("model_sha256"), "model_sha256")
        weights = config.get("model")
        if not isinstance(weights, (str, os.PathLike)) or not str(weights):
            raise ValueError("config.model must retain the original local .pt checkpoint")
        self._checkpoint = Path(weights).expanduser().resolve()
        _verify_file(self._checkpoint, self._model_sha256, ".pt", "Original model")
        engines = manifest.get("engines")
        if not isinstance(engines, list) or not engines or len(engines) > MAX_BATCH:
            raise ValueError("TensorRT manifest requires a nonempty bounded engines list")
        self._engines = {}
        for row in engines:
            if not isinstance(row, dict):
                raise ValueError("Each TensorRT engine entry must be an object")
            batch, shape = row.get("batch"), row.get("input_shape")
            if (type(batch) is not int or not 1 <= batch <= MAX_BATCH or batch in self._engines
                    or not isinstance(shape, list) or any(type(size) is not int for size in shape)
                    or shape != [batch, *INPUT_SHAPE] or row.get("dtype") != "float16"):
                raise ValueError("TensorRT engines require unique static [B,3,608,960] float16 inputs")
            value = row.get("path")
            if not isinstance(value, str) or not value:
                raise ValueError("TensorRT engine path must name a local .engine file")
            path = Path(value).expanduser()
            if not path.is_absolute():
                path = self._manifest_path.parent / path
            if path.suffix.lower() != ".engine":
                raise ValueError("TensorRT engine path must name a local .engine file")
            self._engines[batch] = dict(path=path.resolve(), sha256=_sha256(row.get("sha256"), "engine sha256"))
        # At most one model per qualified batch plus one original PyTorch model.
        # Runtime imgsz/conf/classes/iou changes never grow the cache.
        self._models = {}
        self._active_batch = None
        self._fallback_reason = "not_initialized"

    def _route(self, images):
        if str(self.config.get("device", "cpu")).lower() == "cpu":
            return None, "cpu_device"
        if self.config.get("half", True) is not True:
            return None, "fp16_not_requested"
        if self.config.get("imgsz", 960) != 960:
            return None, "unsupported_imgsz"
        if self.config.get("rect", True) is not True:
            return None, "rect_disabled"
        if len(images) not in self._engines:
            return None, "unsupported_batch"
        shape = images[0].shape
        if any(image.shape != shape for image in images[1:]):
            return None, "mixed_image_shapes"
        if not _rectangle_matches(*shape[:2]):
            return None, "unsupported_input_aspect"
        return len(images), None

    def _predict_many(self, images, cameras, generations, *, single=False):
        # Validate before touching the active model; public metadata checks and
        # tracker/context transactions remain entirely in YoloBackend.
        for image in images:
            self._validate_image(image)
        self._active_batch, self._fallback_reason = self._route(images)
        self._model = self._models.get(self._active_batch)
        return super()._predict_many(images, cameras, generations, single=single)

    def _load(self):
        if self._model is None:
            # Recheck the source before each first model load, including a
            # fallback first loaded after construction or another engine route.
            _verify_file(self._checkpoint, self._model_sha256, ".pt", "Original model")
            path = self._checkpoint
            if self._active_batch is not None:
                row = self._engines[self._active_batch]
                path = row["path"]
                _verify_file(path, row["sha256"], ".engine", "TensorRT engine")
            os.environ["YOLO_AUTOINSTALL"] = "false"
            os.environ["YOLO_OFFLINE"] = "true"
            factory = self._factory
            if factory is None:
                from ultralytics import YOLO
                factory = YOLO
            self._model = factory(str(path), task="detect")
            self._models[self._active_batch] = self._model
        return self._model

    def _predict_options(self):
        options = super()._predict_options()
        if self._active_batch is not None:
            options.update(imgsz=list(INPUT_SHAPE[1:]), rect=False, half=True)
        else:
            options.setdefault("rect", True)
        return options

    @property
    def runtime_info(self):
        loaded = self._model is not None
        engine = self._engines.get(self._active_batch) if loaded else None
        runtime = "tensorrt" if engine else "pytorch" if loaded else "uninitialized"
        return dict(super().runtime_info, runtime=runtime,
                    engine=str(engine["path"]) if engine else None, engine_batch=self._active_batch if engine else None,
                    tensorrt_manifest=str(self._manifest_path), model_sha256=self._model_sha256,
                    fallback_reason=self._fallback_reason)
