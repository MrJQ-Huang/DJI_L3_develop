"""Ultralytics detection adapter. No GUI/ROS imports or implicit weight downloads.

Official APIs: https://docs.ultralytics.com/modes/predict/
https://docs.ultralytics.com/reference/engine/results/
"""
import copy
import math
import os
from pathlib import Path

from ..tracking import CameraTracker

DEFAULT_CLASSES = (0, 1, 2, 3, 5, 7)  # person, bicycle, car, motorcycle, bus, truck


class YoloBackend:
    def __init__(self, config: dict, *, model=None, model_factory=None):
        self.config = dict(config)
        self.config.setdefault("classes", list(DEFAULT_CLASSES))
        self._model = model
        self._factory = model_factory
        self.tracker = CameraTracker(**self.config.get("tracker", {}))
        self._contexts = {}

    def _load(self):
        if self._model is not None:
            return self._model
        weights = self.config.get("model") or os.environ.get("PERCEPTION_MODEL")
        if not weights:
            raise FileNotFoundError("请显式准备本地 .pt 权重并设置 PERCEPTION_MODEL 或 model；禁止自动下载")
        path = Path(weights).expanduser().resolve()
        if path.suffix.lower() != ".pt" or not path.is_file() or path.stat().st_size == 0:
            raise FileNotFoundError(f"需要已准备的非空本地 .pt 权重（禁止自动下载）: {path}")
        factory = self._factory
        if factory is None:
            # Must be set before Ultralytics imports its dependency auto-installer.
            os.environ["YOLO_AUTOINSTALL"] = "false"
            os.environ["YOLO_OFFLINE"] = "true"
            from ultralytics import YOLO
            factory = YOLO
        self._model = factory(str(path), task="detect")
        return self._model

    def reset(self, camera=None):
        self.tracker.reset(camera)
        if camera is None:
            self._contexts.clear()
        else:
            self._contexts.pop(camera, None)

    def set_frame_context(self, request):
        """Optional hook for source timestamps/counters; keeps predict API stable."""
        self._contexts[request["camera"]] = dict(request)

    @property
    def runtime_info(self):
        backend = getattr(getattr(self._model, "predictor", None), "model", None)
        actual = getattr(backend, "fp16", None)
        return {"precision": "fp16" if actual is True else "fp32" if actual is False else "unknown",
                "device": str(getattr(backend, "device", self.config.get("device", "unknown")))}

    def set_runtime_settings(self, settings):
        """Worker-thread-only hook; validate completely before replacing options.

        The existing model/device is retained. Never call concurrently with
        predict/predict_batch: the caller serializes settings and inference.
        """
        from ..runtime.settings import validate_settings
        settings = validate_settings(settings, allow_initial=True)
        self.config = dict(self.config, conf=settings["conf"], iou=settings["iou"],
                           imgsz=settings["imgsz"], classes=settings["classes"])

    @staticmethod
    def _validate_image(image_bgr):
        import numpy as np
        if (not isinstance(image_bgr, np.ndarray) or image_bgr.dtype != np.uint8
                or image_bgr.ndim != 3 or image_bgr.shape[2] != 3 or image_bgr.size == 0):
            raise ValueError("image_bgr must be a nonempty HWC uint8 BGR image")

    def _predict_options(self):
        options = {key: self.config[key] for key in
                   ("conf", "iou", "imgsz", "device", "max_det", "classes", "half", "rect")
                   if self.config.get(key) is not None}
        # CPU fallback must stay usable; half precision is a GPU optimization.
        if str(options.get("device", "")).lower() == "cpu":
            options["half"] = False
        return options

    @staticmethod
    def _decode(result, image):
        height, width = image.shape[:2]
        original_shape = getattr(result, "orig_shape", None)
        if original_shape is not None and tuple(original_shape) != (height, width):
            raise ValueError("Model result orig_shape does not match input image")
        boxes = result.boxes
        if boxes is None:
            raise ValueError("Detection backend requires a model with boxes output")
        coords = boxes.xyxy.cpu().tolist()
        scores = boxes.conf.cpu().tolist()
        classes = boxes.cls.cpu().tolist()
        if not len(coords) == len(scores) == len(classes):
            raise ValueError("Inconsistent model box output")
        detections = []
        for bbox, score, cls in zip(coords, scores, classes):
            if len(bbox) != 4 or not all(math.isfinite(float(v)) for v in [*bbox, score, cls]):
                raise ValueError("Nonfinite model detection")
            x1, y1, x2, y2 = bbox
            bbox = [max(0., min(float(width), x1)), max(0., min(float(height), y1)),
                    max(0., min(float(width), x2)), max(0., min(float(height), y2))]
            if bbox[2] <= bbox[0] or bbox[3] <= bbox[1]:
                continue
            class_id = int(cls)
            if class_id < 0 or cls != class_id or not 0 <= score <= 1:
                raise ValueError("Invalid model class or confidence")
            names = result.names
            label = names.get(class_id, str(class_id)) if isinstance(names, dict) else names[class_id]
            detections.append(dict(bbox_xyxy=bbox, class_id=class_id, label=str(label),
                                   confidence=float(score), track_id=None, distance_m=None,
                                   distance_quality={"reason": "no_pointcloud"},
                                   position_m=None, lidar_id=None))
        return detections

    def _tracking_options(self, camera, generation):
        context = self._contexts.get(camera)
        options = {}
        if context is not None:
            if context["generation"] != generation:
                raise ValueError("Tracking context generation mismatch")
            options["timestamp"] = context.get("tracking_timestamp", context.get(
                "received_monotonic") if context.get("clock_domain") == "host_monotonic" else context.get("timestamp"))
            frame_id = context.get("frame_id", "")
            if isinstance(frame_id, str) and frame_id.isdecimal() and len(frame_id) <= 20:
                options["frame_index"] = int(frame_id)
        return options

    def _predict_many(self, images, cameras, generations, *, single=False):
        for image in images:
            self._validate_image(image)
        tracking = self.config.get("tracking", True)
        contexts = [self._tracking_options(camera, generation) if tracking else {}
                    for camera, generation in zip(cameras, generations)]
        results = list(self._load().predict(
            source=images[0] if single else images, stream=False, verbose=False,
            save=False, **self._predict_options()))
        if len(results) != len(images):
            raise ValueError(f"Model result count {len(results)} does not match input count {len(images)}")
        # Decode the entire batch before touching tracking or consuming contexts.
        detections = [self._decode(result, image) for result, image in zip(results, images)]
        if tracking:
            # Tracking can reject stale counters/timestamps late in a batch. Stage
            # all updates so a rejected batch never advances only some cameras.
            tracker = self.tracker
            if not single:
                tracker = copy.copy(self.tracker)
                # CameraTracker only mutates states for the cameras it updates.
                # Avoid copying all ten cameras for every small microbatch.
                tracker._states = dict(self.tracker._states)
                for camera in cameras:
                    if camera in tracker._states:
                        tracker._states[camera] = copy.deepcopy(tracker._states[camera])
            detections = [tracker.update(items, camera, generation, **context)
                          for items, camera, generation, context in
                          zip(detections, cameras, generations, contexts)]
            self.tracker = tracker
        for camera in cameras:
            self._contexts.pop(camera, None)
        return detections

    def predict(self, image_bgr, camera: str, generation: str) -> list[dict]:
        """Infer one image, retaining the original ndarray source convention."""
        return self._predict_many([image_bgr], [camera], [generation], single=True)[0]

    def predict_batch(self, images, *, cameras, generations) -> list[list[dict]]:
        """Infer an ordered list of BGR frames in one model call.

        Metadata lengths must match; cameras must be distinct within a batch
        because set_frame_context stores one pending context per camera. Empty
        batches return [] without loading a model. Mixed image sizes are valid.
        A failure raises for the whole batch and retains all pending contexts and
        tracker state. Calls/settings/context updates must be serialized by the
        owner, exactly as for predict(). No scheduler or padding is hidden here.
        """
        if any(not isinstance(value, (list, tuple)) for value in (images, cameras, generations)):
            raise ValueError("images, cameras and generations must be lists or tuples")
        images, cameras, generations = list(images), list(cameras), list(generations)
        if not len(images) == len(cameras) == len(generations):
            raise ValueError("images, cameras and generations must have matching lengths")
        if any(not isinstance(c, str) or not c for c in cameras):
            raise ValueError("cameras must contain nonempty strings")
        if len(set(cameras)) != len(cameras):
            raise ValueError("cameras must be distinct within a batch")
        if any(not isinstance(g, str) or not g for g in generations):
            raise ValueError("generations must contain nonempty strings")
        if self.config.get("tracking", True) and any(c not in {f"cam{i}" for i in range(1, 11)} for c in cameras):
            raise ValueError("Expected cam1..cam10 with tracking enabled")
        if not images:
            return []
        return self._predict_many(images, cameras, generations)
