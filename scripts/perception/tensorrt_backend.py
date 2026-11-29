"""Opt-in manifest-backed engines, using the production YOLO/NMS/decode API.

Keep config.model and the worker manager's --model set to the original .pt.
Select this class explicitly with backend='scripts.perception.tensorrt_backend:TensorRTBackend'.
No engine is selected by the default production backend or by importing this file.
"""
import hashlib
import importlib.metadata
import json
import os
from pathlib import Path

from calibration_system.perception.backends.yolo import YoloBackend


def digest(path):
    with Path(path).open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


class TensorRTBackend(YoloBackend):
    def __init__(self, config, *, model_factory=None):
        super().__init__(config, model_factory=model_factory)
        path = Path(config["tensorrt_engine_manifest"]).expanduser().resolve(strict=True)
        manifest = json.loads(path.read_text())
        self._manifest_path = str(path)
        self._checkpoint = Path(config["model"]).expanduser().resolve(strict=True)
        if self._checkpoint.suffix != ".pt" or digest(self._checkpoint) != manifest["model_sha256"]:
            raise ValueError("TensorRT manifest must match the original local .pt checkpoint")
        self._model_hash = manifest["model_sha256"]
        self._expected_trt = manifest.get("expected_trt", "10.16.2.10")
        self._shape = manifest.get("runtime_settings", {}).get("input_shape", [608, 960])
        self._frame_shape = tuple(manifest.get("verified_original_frame_shape", [1200, 1920, 3]))
        self._engines = {}
        for row in manifest["candidates"]:
            batch = row["batch"]
            inputs = [binding for binding in row["bindings"] if "INPUT" in binding["mode"]]
            outputs = [binding for binding in row["bindings"] if "OUTPUT" in binding["mode"]]
            if (type(batch) is not int or batch not in (1, 2, 4) or batch in self._engines
                    or len(inputs) != 1 or inputs[0]["shape"] != [batch, 3, *self._shape]
                    or inputs[0]["dtype"] != "float16" or not outputs
                    or any(binding["dtype"] != "float16" for binding in outputs)
                    or not row.get("fp16_io")):
                raise ValueError("Candidate requires valid static FP16 input/output bindings")
            artifact = Path(row["engine"]).expanduser().resolve(strict=True)
            if artifact.suffix != ".engine":
                raise ValueError("Manifest engine must be a prepared local .engine")
            self._engines[batch] = dict(row, engine=str(artifact))
        if 1 not in self._engines:
            raise ValueError("A batch1 engine is required for this runtime candidate")
        self._models = {}
        self._active_batch = None
        self._fallback_reason = "not_initialized"

    def _predict_many(self, images, cameras, generations, *, single=False):
        for image in images:
            self._validate_image(image)
        batch = len(images)
        if self.config.get("imgsz", 960) != 960:
            reason = "imgsz differs from verified 960 rect export"
        elif not self.config.get("half", True) or str(self.config.get("device", "cpu")).lower() == "cpu":
            reason = "FP16 CUDA inference is not requested"
        elif batch not in self._engines:
            reason = f"no static engine for batch {batch}"
        elif any(tuple(image.shape) != self._frame_shape for image in images):
            reason = "source dimensions differ from verified 1200x1920 frames"
        else:
            reason = None
        self._active_batch = batch if reason is None else None
        self._fallback_reason = reason
        self._model = self._models.get(self._active_batch)
        # All prediction, Ultralytics NMS, box scaling, dictionary decoding,
        # tracking/context consumption and batch validation remain inherited.
        return super()._predict_many(images, cameras, generations, single=single)

    def _load(self):
        if self._model is None:
            artifact = self._checkpoint
            if self._active_batch is not None:
                if importlib.metadata.version("tensorrt") != self._expected_trt:
                    raise ValueError("TensorRT Python version differs from the reviewed engine manifest")
                row = self._engines[self._active_batch]
                artifact = Path(row["engine"])
                if digest(artifact) != row["sha256"]:
                    raise ValueError("TensorRT engine checksum differs from reviewed manifest")
            os.environ["YOLO_AUTOINSTALL"] = "false"
            os.environ["YOLO_OFFLINE"] = "true"
            factory = self._factory
            if factory is None:
                from ultralytics import YOLO
                factory = YOLO
            self._model = factory(str(artifact), task="detect")
            self._models[self._active_batch] = self._model
        return self._model

    def _predict_options(self):
        options = super()._predict_options()
        if self._active_batch is not None:
            options.update(imgsz=list(self._shape), rect=False, half=True)
        else:
            options["rect"] = True
        return options

    @property
    def runtime_info(self):
        engine = self._engines.get(self._active_batch)
        return dict(super().runtime_info, runtime="tensorrt" if engine else "pytorch",
                    engine=engine["engine"] if engine else None,
                    engine_batch=self._active_batch, engine_manifest=self._manifest_path,
                    model_sha256=self._model_hash, fallback_reason=self._fallback_reason)
