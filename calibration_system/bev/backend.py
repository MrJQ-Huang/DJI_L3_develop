"""Worker-only inference adapter. Heavy imports occur on first authorized input."""
import hashlib
import importlib
import importlib.util
from pathlib import Path
import sys
import threading
import weakref

import numpy as np

from .protocol import Unavailable, read_object, validate_prediction

CHECKPOINT_SHA256 = "3103e01c9d4173ac8d1959ffe8a4cb6523b63210fe80f8d25de715b64352297d"


class _UndistortMapCache:
    """One immutable map pair, owned by one Geometry and released with it."""
    def __init__(self):
        self.lock = threading.Lock()
        self.key = None
        self.maps = None

    def get(self, key, K, D, size):
        import cv2
        with self.lock:
            if self.key != key:
                # undistort uses fixed-point INTER_LINEAR maps. Float maps can
                # choose different interpolation bins and change output pixels.
                maps = cv2.initUndistortRectifyMap(K, D, None, K, size, cv2.CV_16SC2)
                for array in maps:
                    array.flags.writeable = False
                self.maps, self.key = maps, key
            return self.maps


def _undistort_frame(raw, geometry):
    import cv2
    cam = geometry.camera
    # Capture calibration values used both in the key and map construction.
    K, D = np.array(cam.K, copy=True), np.array(cam.D, copy=True)
    size = (raw.shape[1], raw.shape[0])
    key = (getattr(geometry, "digest", None), size,
           K.shape, K.dtype.str, K.tobytes(), D.shape, D.dtype.str, D.tobytes())
    cache = getattr(geometry, "_bev_undistort_cache", None)
    if cache is None:
        # Geometry has an instance dictionary. setdefault gives concurrent
        # first callers the same cache; no process-global map registry survives.
        cache = vars(geometry).setdefault("_bev_undistort_cache", _UndistortMapCache())
    map1, map2 = cache.get(key, K, D, size)
    return cv2.remap(raw, map1, map2, cv2.INTER_LINEAR,
                     borderMode=cv2.BORDER_CONSTANT, borderValue=0)


def prepare_frame(frame, geometry, mode):
    """Match the bundle's inference transform, with explicit sensor geometry."""
    if frame.intensity is None:
        raise Unavailable("needs_input", "measured_intensity_missing_xyz_only_exchange")
    if not len(frame.xyz):
        raise Unavailable("waiting_input", "empty_complete_cloud")
    if not np.isfinite(frame.xyz).all() or not np.isfinite(frame.intensity).all():
        raise Unavailable("needs_input", "nonfinite_measured_points")
    geometry.validate_inputs(frame.request, frame.metadata)
    points = np.empty((len(frame.xyz), 4), dtype=np.float32)
    points[:, :3] = frame.xyz
    conversion = geometry.intensity
    points[:, 3] = frame.intensity * conversion["scale"] + conversion["offset"]
    # Original transform_xyz uses float64 T then stores into float32 points.
    points[:, :3] = points[:, :3] @ geometry.T[:3, :3].T + geometry.T[:3, 3]
    projection = geometry.camera.K @ geometry.camera_from_model[:3]
    image_aug = np.diag([1936 / geometry.camera.width, 1216 / geometry.camera.height, 1.])
    projection4 = np.eye(4, dtype=np.float32)
    projection4[:3] = image_aug @ projection
    xyz1 = np.concatenate([points[:, :3], np.ones((len(points), 1), np.float32)], axis=1)
    projected = xyz1 @ projection4.T
    depth = projected[:, 2]
    u, v = projected[:, 0] / np.maximum(depth, 1e-6), projected[:, 1] / np.maximum(depth, 1e-6)
    visible = (depth > 0) & (u >= 0) & (u < 1936) & (v >= 0) & (v < 1216)
    bounds = np.array([0, -25.6, -3, 51.2, 25.6, 2], np.float32)
    keep = visible & ((points[:, :3] >= bounds[:3]) & (points[:, :3] < bounds[3:])).all(1)
    points = points[keep]
    if not len(points):
        raise Unavailable("waiting_input", "no_points_in_proven_frustum_and_model_range")
    if not np.isfinite(points).all():
        raise Unavailable("needs_input", "converted_points_nonfinite")
    image = None
    if mode == "CL":
        import cv2
        cam = geometry.camera
        raw = frame.image_bgr
        # Both FOV and inference use pinhole K; displayed projections use raw D.
        if cam.D is not None and np.any(cam.D):
            raw = _undistort_frame(raw, geometry)
        image = cv2.resize(raw, (1936, 1216), interpolation=cv2.INTER_LINEAR)
    return dict(points=points, image=image, projection4=projection4, image_aug=image_aug,
                input_point_count=len(frame.xyz), model_point_count=len(points))


class BundleBackend:
    def __init__(self, config, mode):
        root = Path(config.bundle_dir).resolve()
        if not root.is_dir():
            raise Unavailable("model_unavailable", "runtime_bundle_not_extracted")
        manifest = read_object(root / "manifest.json")
        if manifest.get("checkpoint_sha256") != CHECKPOINT_SHA256:
            raise ValueError("unexpected_frozen_checkpoint_manifest")
        digest = hashlib.sha256()
        with (root / "weights/frozen_six_mode.pth").open("rb") as stream:
            for chunk in iter(lambda: stream.read(8 * 1024 * 1024), b""):
                digest.update(chunk)
        if digest.hexdigest() != CHECKPOINT_SHA256:
            raise ValueError("frozen_checkpoint_hash_mismatch")
        # Use an isolated package name: never shadow the host's `runtime` module.
        name = "_agpc_bev_bundle_" + hashlib.sha256(str(root).encode()).hexdigest()[:12]
        if name not in sys.modules:
            spec = importlib.util.spec_from_file_location(name, root / "runtime/__init__.py",
                                                         submodule_search_locations=[str(root / "runtime")])
            package = importlib.util.module_from_spec(spec)
            sys.modules[name] = package
            spec.loader.exec_module(package)
        self.runtime = importlib.import_module(name + ".runtime")
        import torch
        self.torch, self.mode = torch, mode
        torch.backends.cuda.matmul.allow_tf32 = False
        torch.backends.cudnn.allow_tf32 = False
        # Exhaustive autotuning cost over 50s on the first real CL frame.
        # The static FP32 channels-last path retains its measured speedup
        # without a long cold-start search or reduced arithmetic precision.
        torch.backends.cudnn.benchmark = False
        self.model = self.runtime.FrontLCL(mode)
        self.coverage = self.model.load_frozen()
        self.model.to(config.device).eval()
        self._image_layout_hook = None
        self._image_engine_runner = None
        self._model_adapter = None
        self._torch_image_backbone = self._torch_image_neck = None
        self._image_engine_required = config.image_engine_required
        self._image_engine_failure = None
        if mode == "CL":
            # Restrict NHWC to the image CNN. Pillar/scatter/NMS and their
            # tensor contracts stay unchanged. This passed the original FP32
            # fixture tolerances; TF32/autocast remain disabled.
            self.model.image_backbone.to(memory_format=torch.channels_last)
            self.model.image_neck.to(memory_format=torch.channels_last)
            self._install_image_layout_hook(self.model.image_backbone)
        self.coverage = dict(self.coverage, execution=dict(
            precision="fp32", tf32=False, inference_mode=True,
            image_memory_format="channels_last" if mode == "CL" else None,
            cudnn_autotune=False), image_backend="torch" if mode == "CL" else "not_used")
        if mode == "CL" and config.image_engine_manifest is not None:
            self._configure_image_engine(config)
        if mode == "CL" and getattr(config, "model_adapter_manifest", None) is not None:
            self._configure_model_adapter(config)

    def _configure_model_adapter(self, config):
        try:
            from .model_adapter import load_adapter, projection_binding_from_config
            head = self.model.v19_head.conv_cls
            if (self.model.v19_head.num_classes != 3 or head.weight.shape[0] % 3
                    or head.weight.dtype != self.torch.float32):
                raise ValueError("pedestrian adapter requires the original FP32 three-class head")
            selected = head.weight.detach()[0::3].cpu().numpy().copy()
            weights, metadata = load_adapter(config.model_adapter_manifest,
                source_weights=selected, profile_path=config.geometry_profile,
                projection_identity=projection_binding_from_config(config))
            from .proposal_adapter import PedestrianProposalAdapter
            self._model_adapter = PedestrianProposalAdapter(self.model.v19_head, weights, self.torch)
            self.coverage["domain_adapter"] = metadata
        except Exception:
            self.close()
            raise  # An explicitly selected model must never silently fall back.

    def _install_image_layout_hook(self, backbone):
        self._remove_image_layout_hook()
        torch = self.torch
        self._image_layout_hook = backbone.register_forward_pre_hook(
            lambda module, args: (args[0].contiguous(memory_format=torch.channels_last),))

    def _remove_image_layout_hook(self):
        hook = getattr(self, "_image_layout_hook", None)
        self._image_layout_hook = None
        if hook is not None:
            hook.remove()

    def _create_image_engine_runner(self, config):
        # The runner owns manifest/engine/checkpoint/device/precision validation.
        # Keep TensorRT entirely out of default Torch and L imports.
        from .image_engine import ImageEncoder
        return ImageEncoder(config.image_engine_manifest, device=config.device,
                            checkpoint_path=Path(config.bundle_dir) / "weights/frozen_six_mode.pth").eval()

    def _image_engine_metadata(self, backend, reason=None, metadata=None):
        self.coverage["image_backend"] = backend
        self.coverage["execution"] = dict(self.coverage["execution"],
            image_memory_format="contiguous" if backend.startswith("tensorrt") else "channels_last")
        self.coverage["image_engine"] = dict(manifest=self._image_engine_manifest,
                                             required=self._image_engine_required)
        if metadata is not None:
            self.coverage["image_engine"]["runner"] = metadata
        if reason is not None:
            self.coverage["image_engine"]["reason"] = reason

    def _close_image_engine(self):
        runner = getattr(self, "_image_engine_runner", None)
        self._image_engine_runner = None
        if runner is not None:
            runner.close()

    def _configure_image_engine(self, config):
        self._image_engine_manifest = str(config.image_engine_manifest)
        # Never replace modules before all original frozen CL tensors load.
        if (self.coverage.get("strict") is not True or self.coverage.get("required_tensors") != 437
                or self.coverage.get("loaded_tensors") != 437):
            self.close()
            raise ValueError("image_engine_requires_strict_437_tensor_CL_load")
        self._torch_image_backbone = self.model.image_backbone
        self._torch_image_neck = self.model.image_neck
        try:
            runner = self._create_image_engine_runner(config)
            self._image_engine_runner = runner
            owner = weakref.ref(self)

            class ImageAdapter(self.torch.nn.Module):
                def forward(self, image):
                    backend = owner()
                    if backend is None:
                        raise RuntimeError("image backend is closed")
                    return backend._encode_image(image)

            self._remove_image_layout_hook()
            self.model.image_backbone = ImageAdapter().eval()
            self.model.image_neck = self.torch.nn.Identity()
            self._image_engine_metadata("tensorrt", metadata=getattr(runner, "provenance", None))
        except Exception as exc:
            self._image_engine_failure = type(exc).__name__ + ":" + str(exc)
            try:
                self._close_image_engine()
            except Exception as cleanup:
                self._image_engine_failure += "; close:" + str(cleanup)
            if self._image_engine_required:
                self.close()
                raise
            # Initialization never leaves a partially replaced model active.
            self.model.image_backbone = self._torch_image_backbone
            self.model.image_neck = self._torch_image_neck
            self._install_image_layout_hook(self._torch_image_backbone)
            self._image_engine_metadata("torch_fallback", self._image_engine_failure)

    def _encode_image(self, image):
        runner = self._image_engine_runner
        if runner is not None:
            try:
                return runner(image.contiguous())
            except Exception as exc:
                self._image_engine_failure = type(exc).__name__ + ":" + str(exc)
                try:
                    self._close_image_engine()
                except Exception as cleanup:
                    self._image_engine_failure += "; close:" + str(cleanup)
                if self._image_engine_required:
                    self._image_engine_metadata("tensorrt_error", self._image_engine_failure)
                    raise
                self._install_image_layout_hook(self._torch_image_backbone)
                self._image_engine_metadata("torch_fallback", self._image_engine_failure)
        if self._image_engine_required:
            raise RuntimeError("required image engine failed: " + str(self._image_engine_failure))
        # Keep adapter+Identity installed after a forward failure. The adapter
        # returns the COMPLETE original CNN/FPN pipeline, exactly once per call.
        return self._torch_image_neck(self._torch_image_backbone(image))

    def predict(self, prepared, frame, geometry):
        rt, torch, mode = self.runtime, self.torch, self.mode
        mask = np.array([mode == "CL", True, False], dtype=bool)
        inputs = dict(lidar_points=torch.from_numpy(prepared["points"]), modality_mask=torch.from_numpy(mask))
        if mode == "CL":
            inputs["imgs"] = torch.from_numpy(prepared["image"].copy()).permute(2, 0, 1)
            inputs["camera_valid_mask"] = torch.ones(1, dtype=torch.bool)
        metadata = dict(sample_idx=0, frame_id=frame.request["frame_id"], sensor_mode=mode,
                        modality_mask=mask.tolist(), img_path="", lidar_path="",
                        box_type_3d=rt.LiDARInstance3DBoxes, box_mode_3d=rt.Box3DMode.LIDAR,
                        lidar2img=prepared["projection4"], lidar2cam=geometry.camera_from_model,
                        cam2img=geometry.camera.K, img_shape=(1216, 1936), ori_shape=(geometry.camera.height, geometry.camera.width),
                        input_shape=(1216, 1936), reference_aug=np.eye(4), image_aug=prepared["image_aug"],
                        transformation_3d_flow=[], flip=False, scale_factor=(1., 1.), img_crop_offset=(0., 0.))
        sample = rt.Det3DDataSample(metainfo=metadata)
        batch = rt.pseudo_collate([dict(inputs=inputs, data_samples=sample)])
        with torch.inference_mode():
            infer = lambda: rt.serialize(self.model.predict(batch)[0])
            adapter = getattr(self, '_model_adapter', None)
            prediction = adapter.run(infer) if adapter is not None else infer()
        return validate_prediction(prediction)

    def predict_fixture(self, frame_path):
        """Execute the packaged raw fixture loader and this already-loaded model."""
        batch = self.runtime.pseudo_collate([self.runtime.load_frame(frame_path, self.mode)])
        with self.torch.inference_mode():
            infer = lambda: self.runtime.serialize(self.model.predict(batch)[0])
            adapter = getattr(self, '_model_adapter', None)
            prediction = adapter.run(infer) if adapter is not None else infer()
        return validate_prediction(prediction)

    def close(self):
        if getattr(self, '_model_adapter', None) is not None:
            self._model_adapter.close()
            self._model_adapter = None
        """Release model tensors; the isolated worker keeps only import state."""
        if getattr(self, "model", None) is not None:
            try:
                self._remove_image_layout_hook()
                self._close_image_engine()
            finally:
                self.model = None
                self._torch_image_backbone = self._torch_image_neck = None
                import gc
                gc.collect()
                if self.torch.cuda.is_available():
                    self.torch.cuda.empty_cache()
