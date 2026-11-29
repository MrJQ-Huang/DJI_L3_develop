"""Optional live fusion. Failure never discards visual boxes or invents range."""
from contextlib import contextmanager
from pathlib import Path
import time


def clear_ranges(detections, reason="fusion_unavailable", **quality):
    return [dict(d, distance_m=None, position_m=None, lidar_id=None,
                 distance_quality={"status": "rejected", "reason": reason, **quality})
            for d in detections]


class RuntimeFusion:
    def __init__(self, config, *, engine=None, clock=time.monotonic):
        self.config = dict(config)
        self.engine = engine
        self.clock = clock
        self.retry_at = 0.
        self.last_error = None
        self.last_timings = {}
        self._generations = {}
        self._blocked_generations = {}
        root = Path(config.get("runtime_dir", "data/perception/runtime"))
        self.cloud_root = Path(config.get("lidar_runtime_dir") or root / "clouds").expanduser().resolve()

    @contextmanager
    def _measure(self, stage):
        started = time.perf_counter()
        try:
            yield
        finally:
            self.last_timings[stage] += (time.perf_counter() - started) * 1000

    def fuse(self, request, detections):
        from ..fusion import FusionEngine, load_cloud, history_manifest_path, load_nearest_cloud
        from ..calibration import load_session
        self.last_timings = dict(session_check_ms=0., session_load_ms=0.,
                                 cloud_read_ms=0., association_ms=0., empty_frame=False)
        camera, generation = request.get("camera"), request.get("generation")
        # Check independently of detections: an empty frame must not hide a
        # calibration change or force an already-new generation to reset twice.
        with self._measure("session_check_ms"):
            changed = self.engine is not None and not self.engine.calibration.is_current()
        if changed:
            self._blocked_generations.update(self._generations)
            self.engine = None
            self.retry_at = 0.
        if camera in self._blocked_generations and self._blocked_generations[camera] == generation:
            self.last_error = "calibration_session_changed: new request generation required"
            return clear_ranges(detections, "calibration_session_changed", error=self.last_error)
        self._blocked_generations.pop(camera, None)
        self._generations[camera] = generation
        if self.engine is None and self.clock() < self.retry_at:
            return clear_ranges(detections, error=self.last_error)
        try:
            if self.engine is None:
                session_path = self.config.get("calibration_session")
                if not session_path:
                    raise ValueError("fusion_enabled requires calibration_session (host path)")
                with self._measure("session_load_ms"):
                    self.engine = FusionEngine(load_session(Path(session_path).expanduser()),
                        max_time_delta_s=self.config.get("fusion_max_time_delta_s", .1),
                        temporal_association=True)
            # No target can receive a range. Still perform the session/generation
            # checks above on EVERY empty frame, but do not read or project full
            # clouds for an empty association. Nonempty frames retain all checks,
            # hashes and the original nearest-single-frame time gate, without TTL
            # caching of either calibration validity or cloud payloads.
            if not detections:
                self.last_timings["empty_frame"] = True
                self.last_error = None
                return []
            clouds, errors, calibration_rejections = [], [], []
            # The bounded history index selects one full frame before loading
            # pixels/points. The engine independently rechecks the same time gate.
            # A present history manifest is authoritative even when stopped,
            # expired or corrupt; never bypass it with an old latest NPZ.
            for lidar in self.engine.calibration.lidars:
                if Path(lidar).name != lidar:
                    raise ValueError("Invalid registered lidar filename")
                # Eligibility is independent of whether this sensor happened
                # to publish a time-matched cloud. Diagnose every registered
                # pair, and avoid reading a full cloud that cannot be used.
                # Lightweight embedding engines may lack this optional hook;
                # the production FusionEngine always rechecks the pair itself.
                check_pair = getattr(self.engine.calibration, "measurement_errors", None)
                rejected = check_pair(camera, lidar) if callable(check_pair) else []
                if rejected:
                    calibration_rejections.append(dict(lidar_id=lidar,
                        reason="calibration_invalid", details=list(rejected)))
                    continue
                path = self.cloud_root / f"{lidar}.npz"
                manifest = history_manifest_path(self.cloud_root, lidar)
                try:
                    with self._measure("cloud_read_ms"):
                        cloud = None
                        if not manifest.exists() and path.exists():
                            cloud = load_cloud(path)  # Legacy latest-only producer.
                        # Recheck after a legacy read in case a new writer just
                        # published its waiting/running generation manifest.
                        if manifest.exists():
                            cloud = load_nearest_cloud(
                                self.cloud_root, lidar, timestamp=request.get("received_monotonic"),
                                clock_domain=request.get("clock_domain"),
                                max_time_delta_s=self.engine.max_time_delta_s, now=self.clock())
                        if cloud is not None:
                            if cloud.lidar_id != lidar:
                                raise ValueError("Cloud filename/lidar identity mismatch")
                            clouds.append(cloud)
                except Exception as exc:
                    errors.append(f"{lidar}: {type(exc).__name__}: {exc}"[:1000])
            with self._measure("association_ms"):
                fused = self.engine.fuse(request, detections, clouds)
            if calibration_rejections:
                all_blocked = len(calibration_rejections) == len(self.engine.calibration.lidars)
                for detection in fused:
                    quality = dict(detection.get("distance_quality", {}))
                    quality["calibration_rejections"] = calibration_rejections
                    if all_blocked and quality.get("reason") == "no_cloud":
                        quality.update(reason="calibration_invalid", sources=calibration_rejections)
                    detection["distance_quality"] = quality
            self.last_error = "; ".join(errors) or None
            if errors:
                for detection in fused:
                    detection["distance_quality"] = dict(detection["distance_quality"], source_errors=errors)
            if any(d.get("distance_quality", {}).get("reason") == "calibration_session_changed" for d in fused):
                self._blocked_generations.update(self._generations)
                self.engine = None
                self.retry_at = self.clock() + self.config.get("retry_interval_s", 5.)
                self.last_error = "calibration_session_changed"
            return fused
        except Exception as exc:
            self.last_error = f"{type(exc).__name__}: {exc}"[:2000]
            self.engine = None
            self.retry_at = self.clock() + self.config.get("retry_interval_s", 5.)
            return clear_ranges(detections, error=self.last_error)
