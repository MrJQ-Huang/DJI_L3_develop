"""Replaceable inference backends; importing this module does not load torch.

Required: predict(image_bgr, camera, generation) -> list[dict].
Optional: predict_batch(images, *, cameras, generations) -> list[list[dict]],
with one output list per input in the same order. Callers feature-detect this
method and keep the single-image fallback for third-party backends. Optional
reset, set_frame_context, set_runtime_settings and runtime_info hooks are
worker-owned and serialized with inference; backends are not thread-safe.
"""
import importlib


def load_backend(config):
    """Load a trusted local class specified by backend='package.module:Class'."""
    target = config.get("backend", "calibration_system.perception.backends.yolo:YoloBackend")
    module, separator, name = target.partition(":")
    if not separator or not module or not name:
        raise ValueError("backend must be 'package.module:Class'")
    backend = getattr(importlib.import_module(module), name)(config)
    if not callable(getattr(backend, "predict", None)):
        raise TypeError("backend must implement predict(image_bgr, camera, generation)")
    return backend
