"""One process, one model, round-robin latest-frame scheduling.

Worker(config, backend=None).step() processes an available bounded batch.
Defaults preserve single-frame synchronous operation; batch_size/async_fusion opt in.
run(stop_event=None, install_signals=True) handles SIGINT/SIGTERM cooperatively:
an in-flight model call finishes, then model.close() (if available) is called.
health.json reports pid/state/counters/error. An exclusive worker.lock prevents
two worker processes from writing interleaved results into the same runtime.
"""
from concurrent.futures import ThreadPoolExecutor
import copy
import fcntl
import logging
import math
import os
import signal
import threading
import time

from ..backends import load_backend
from .exchange import CAMERAS, IDENTITY_FIELDS, LatestFrameExchange, atomic_json, validate_detections
from .fusion_adapter import RuntimeFusion, clear_ranges
from .settings import RuntimeSettings, inference_config

LOG = logging.getLogger(__name__)


def make_result(request, detections, *, completed_monotonic, inference_ms, error=None):
    result = {key: request[key] for key in IDENTITY_FIELDS}
    result.update(completed_monotonic=completed_monotonic, inference_ms=inference_ms,
                  detections=detections, error=error)
    return result


class Worker:
    def __init__(self, config, *, backend=None, clock=time.monotonic, fusion=None):
        self.config = dict(config)
        self.exchange = LatestFrameExchange(config.get("runtime_dir", "data/perception/runtime"), clock=clock,
            **{key: config[key] for key in ("max_age_s", "future_tolerance_s", "max_pixels") if key in config})
        self.backend = backend
        self.settings = RuntimeSettings(self.exchange.root, config)
        self._step_lock = threading.Lock()
        self.clock = clock
        self.fusion = (fusion if fusion is not None else RuntimeFusion(config, clock=clock)) if config.get("fusion_enabled", False) else None
        self.stop_event = threading.Event()
        self._cursor = 0
        self._seen = {}
        self._watermarks = {}
        self._identities = {}
        self._last_log = {}
        self._retry_at = 0.
        self._last_health = float("-inf")
        self._closed = False
        self.batch_size = config.get("batch_size", 1)
        if type(self.batch_size) is not int or not 1 <= self.batch_size <= len(CAMERAS):
            raise ValueError("batch_size must be an integer from 1 to 10")
        if config.get("request_wakeup", "poll") not in ("poll", "inotify"):
            raise ValueError("request_wakeup must be poll or inotify")
        fusion_workers = config.get('fusion_workers', 1)
        if type(fusion_workers) is not int or not 1 <= fusion_workers <= 2:
            raise ValueError('fusion_workers must be 1 or 2')
        if fusion_workers > 1 and (fusion is not None or not config.get('async_fusion', False)):
            raise ValueError('parallel fusion requires independent built-in asynchronous camera states')
        # RuntimeFusion carries mutable calibration/generation/error state.
        # Never call one instance from multiple threads; each camera still has
        # at most one immutable in-flight association, and owns its own state.
        self._camera_fusion = ({camera: RuntimeFusion(config, clock=clock) for camera in CAMERAS}
                              if self.fusion is not None and fusion_workers > 1 else {})
        self._fusion_executor = (ThreadPoolExecutor(max_workers=fusion_workers, thread_name_prefix="range-fusion")
            if self.fusion is not None and config.get("async_fusion", False) else None)
        # One immutable in-flight result per camera; the bridge keeps its request
        # until final publication. No provisional result can replace a newer box.
        self._fusion_pending = {}
        self.health = dict(version=1, pid=os.getpid(), state="starting", processed=0,
                           published=0, dropped=0, errors=0, last_error=None,
                           fusion_enabled=self.fusion is not None, last_fusion_error=None)
        self.health['fusion_workers'] = fusion_workers if self._fusion_executor else 0
        self.health.update(settings_revision=0, effective_settings=inference_config(self.settings.snapshot()),
                           settings_error=None, settings_supported=backend is None or
                           callable(getattr(backend, "set_runtime_settings", None)))
        for key in ("poll_interval", "retry_interval_s", "error_log_interval_s", "health_interval_s"):
            if key in config and (not math.isfinite(float(config[key])) or float(config[key]) <= 0):
                raise ValueError(f"{key} must be positive")

    def stop(self, *_):
        self.stop_event.set()

    def _error(self, key, exc):
        message = f"{type(exc).__name__}: {exc}"[:2000]
        self.health["errors"] += 1
        self.health["last_error"] = message
        now = self.clock()
        # Keyed by bounded camera/category, not by changing exception text.
        if now - self._last_log.get(key, float("-inf")) >= self.config.get("error_log_interval_s", 30.):
            LOG.error("%s: %s", key, message)
            self._last_log[key] = now
        return message

    def _heartbeat(self, state=None, force=False):
        if state is not None:
            self.health["state"] = state
        now = self.clock()
        if force or now - self._last_health >= self.config.get("health_interval_s", 1.):
            self.health["updated_monotonic"] = now
            atomic_json(self.exchange.root / "health.json", self.health, durable=False)
            self._last_health = now

    def step(self):
        # Ultralytics caches a mutable predictor. Never let a second caller
        # change options or enter the same model while a frame is in flight.
        if not self._step_lock.acquire(blocking=False):
            raise RuntimeError("Worker.step must not run concurrently")
        try:
            return self._step()
        finally:
            self._step_lock.release()

    def _apply_settings(self, snapshot):
        if self.backend is not None:
            apply = getattr(self.backend, "set_runtime_settings", None)
            if not callable(apply):
                raise ValueError("Backend does not support runtime settings")
            apply(snapshot)

    def _fuse_result(self, request, result):
        started = self.clock()
        fusion = self._camera_fusion.get(request['camera'], self.fusion)
        try:
            detections = fusion.fuse(request, result["detections"])
            validate_detections(detections, request["width"], request["height"])
            fusion_error = fusion.last_error
        except Exception as exc:
            fusion_error = f"{type(exc).__name__}: {exc}"[:2000]
            detections = clear_ranges(result["detections"], error=fusion_error)
        completed = self.clock()
        result.update(detections=detections, completed_monotonic=completed,
            fusion_ms=max(0., (completed - started) * 1000), fusion_error=fusion_error,
            fusion_queue_ms=max(0., (started - result["completed_monotonic"]) * 1000),
            fusion_profile=copy.deepcopy(getattr(fusion, "last_timings", {})))
        return result

    def _publish(self, request, result):
        fusion_error = result.get("fusion_error")
        self.health["last_fusion_error"] = fusion_error
        if fusion_error and self.clock() - self._last_log.get("fusion", float("-inf")) >= self.config.get("error_log_interval_s", 30.):
            LOG.error("fusion: %s", fusion_error)
            self._last_log["fusion"] = self.clock()
        self.health["last_frame_timing"] = dict(camera=request["camera"], request_id=request["request_id"],
            received_monotonic=request["received_monotonic"], completed_monotonic=result["completed_monotonic"],
            **{key: result.get(key, 0.) for key in ("queue_ms", "frame_read_ms", "model_ms", "inference_ms", "fusion_ms", "fusion_queue_ms", "batch_size", "batch_ms")},
            fusion_profile=result.get("fusion_profile", {}), detections=len(result["detections"]))
        try:
            if self.exchange.write_result(request, result):
                self.health["published"] += 1
            else:
                self.health["dropped"] += 1
        except Exception as exc:
            self._error("publish", exc)

    def _drain_fusion(self, *, wait=False):
        progressed = False
        for camera, (request, future) in list(self._fusion_pending.items()):
            if wait or future.done():
                result = future.result()
                del self._fusion_pending[camera]
                self._publish(request, result)
                progressed = True
        self.health["fusion_pending"] = len(self._fusion_pending)
        return progressed

    def _step(self):
        if self._closed or self.stop_event.is_set():
            return False
        progressed = self._drain_fusion()
        previous_settings = (self.health["settings_revision"], self.health["settings_error"])
        frame_settings = self.settings.poll(self._apply_settings)
        self.health.update(settings_revision=frame_settings["revision"],
            effective_settings=inference_config(frame_settings), settings_error=self.settings.error,
            configured_batch_size=self.batch_size, async_fusion=self._fusion_executor is not None)
        settings_changed = previous_settings != (frame_settings["revision"], self.settings.error)
        self._heartbeat("degraded" if self.health["last_error"] or self.settings.error else "running",
                        force=settings_changed)
        if self.clock() < self._retry_at:
            return progressed
        # Take only frames already available; never wait for a full batch or for
        # another camera. Fairness advances after every selected request.
        frames = []
        cursor = self._cursor
        limit = self.batch_size
        if self.backend is not None and not callable(getattr(self.backend, "predict_batch", None)):
            limit = 1
        for offset in range(len(CAMERAS)):
            index = (cursor + offset) % len(CAMERAS)
            camera = CAMERAS[index]
            if camera in self._fusion_pending:
                continue
            request = self.exchange.peek(camera)
            if request is None or request == self._seen.get(camera):
                continue
            self._cursor = (index + 1) % len(CAMERAS)
            self._seen[camera] = request
            progressed = True
            try:
                self.exchange.validate(request, self.clock())
                if request["camera"] != camera:
                    raise ValueError("Camera directory identity mismatch")
                if request["received_monotonic"] <= self._watermarks.get(camera, -1.):
                    raise ValueError("Non-increasing frame timestamp")
            except (ValueError, TypeError) as exc:
                self.health["dropped"] += 1
                self._error(camera, exc)
                if limit == 1:
                    return True
                continue
            self._watermarks[camera] = request["received_monotonic"]
            start = self.clock()
            try:
                snapshot = self.exchange.snapshot(camera, request)
                if snapshot is None:
                    self.health["dropped"] += 1
                    continue
                _, image = snapshot
                frames.append((request, image, start, max(0., (self.clock() - start) * 1000)))
            except Exception as exc:
                error = self._error(camera, exc)
                result = make_result(request, [], completed_monotonic=self.clock(), inference_ms=0., error=error)
                result.update(settings_revision=frame_settings["revision"], inference_config=inference_config(frame_settings))
                self.health["processed"] += 1
                self._publish(request, result)
                if limit == 1:
                    return True
            if len(frames) >= limit:
                break
        if not frames:
            return progressed
        error = None
        model_started = self.clock()
        try:
            if self.backend is None:
                self.backend = load_backend(dict(self.config, **inference_config(frame_settings)))
            apply = getattr(self.backend, "set_runtime_settings", None)
            self.health["settings_supported"] = callable(apply)
            if callable(apply):
                apply(frame_settings)
            elif frame_settings["revision"]:
                raise ValueError("Backend does not support runtime settings")
            for request, _, _, _ in frames:
                camera = request["camera"]
                identity = (request["serial"], request["generation"])
                if self._identities.get(camera) != identity:
                    reset = getattr(self.backend, "reset", None)
                    if callable(reset):
                        reset(camera)
                    self._identities[camera] = identity
                context = getattr(self.backend, "set_frame_context", None)
                if callable(context):
                    context(request)
            if self.stop_event.is_set():
                return False
            self._heartbeat("inferencing")
            model_started = self.clock()
            batch_predict = getattr(self.backend, "predict_batch", None)
            if len(frames) > 1 and callable(batch_predict):
                outputs = batch_predict([f[1] for f in frames], cameras=[f[0]["camera"] for f in frames],
                    generations=[f[0]["generation"] for f in frames])
            else:
                outputs = [self.backend.predict(image, camera=r["camera"], generation=r["generation"])
                           for r, image, _, _ in frames]
            if not isinstance(outputs, list) or len(outputs) != len(frames):
                raise ValueError("Backend must return one detection list per input")
            checked = []
            for (request, _, _, _), detections in zip(frames, outputs):
                if not isinstance(detections, list) or not all(isinstance(d, dict) for d in detections):
                    raise ValueError("Backend must return list[dict]")
                detections = clear_ranges(detections, "fusion_disabled" if self.fusion is None else "no_cloud")
                validate_detections(detections, request["width"], request["height"])
                checked.append(detections)
            outputs = checked
            self.health["last_error"] = None
            runtime_info = getattr(self.backend, "runtime_info", None)
            if isinstance(runtime_info, dict):
                self.health["backend_runtime"] = runtime_info
        except Exception as exc:
            error = self._error("inference", exc)
            outputs = [[] for _ in frames]
            self._retry_at = self.clock() + self.config.get("retry_interval_s", 5.)
        completed = self.clock()
        batch_ms = max(0., (completed - model_started) * 1000)
        for (request, _, start, read_ms), detections in zip(frames, outputs):
            result = make_result(request, detections, completed_monotonic=completed,
                                 inference_ms=max(0., (completed - start) * 1000), error=error)
            result.update(queue_ms=max(0., (start - request["received_monotonic"]) * 1000),
                frame_read_ms=read_ms, model_ms=batch_ms, batch_ms=batch_ms, batch_size=len(frames),
                settings_revision=frame_settings["revision"], inference_config=inference_config(frame_settings))
            self.health["processed"] += 1
            if error is None and self.fusion is not None:
                if self._fusion_executor is not None:
                    self._fusion_pending[request["camera"]] = (request,
                        self._fusion_executor.submit(self._fuse_result, request, result))
                    continue
                result = self._fuse_result(request, result)
            elif self.fusion is not None:
                result.update(fusion_ms=0., fusion_error=self.health["last_fusion_error"])
            self._publish(request, result)
        self._drain_fusion()
        self._heartbeat("degraded" if error or self.settings.error else "running", force=error is not None)
        return True

    def close(self):
        with self._step_lock:
            self._close()

    def _close(self):
        if not self._closed:
            self._closed = True
            try:
                if self._fusion_executor is not None:
                    self._fusion_executor.shutdown(wait=True)
                    self._drain_fusion(wait=True)
                close = getattr(self.backend, "close", None)
                if callable(close):
                    close()
            finally:
                self._heartbeat("stopped", force=True)

    def run(self, stop_event=None, *, install_signals=True):
        previous = {}
        wakeup = None
        with (self.exchange.root / "worker.lock").open("a+b") as lock:
            try:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError as exc:
                raise RuntimeError("A worker already owns this runtime directory") from exc
            try:
                if self.config.get('request_wakeup') == 'inotify':
                    try:
                        from .request_wakeup import RequestWakeup
                        wakeup = RequestWakeup(self.exchange.root / 'requests')
                    except (OSError, AttributeError) as exc:
                        self.health['request_wakeup_error'] = str(exc)
                self.health['request_wakeup'] = 'inotify' if wakeup else 'poll'
                if install_signals and threading.current_thread() is threading.main_thread():
                    for signum in (signal.SIGINT, signal.SIGTERM):
                        previous[signum] = signal.signal(signum, self.stop)
                self._heartbeat("running", force=True)
                while not self.stop_event.is_set() and not (stop_event and stop_event.is_set()):
                    if not self.step():
                        pause = min(self.config.get("poll_interval", .03), .5)
                        if self._fusion_pending:
                            pause = min(pause, .005)  # Futures finish without a file notification.
                        if wakeup is not None:
                            try:
                                wakeup.wait(pause)
                            except (OSError, ValueError) as exc:
                                self.health['request_wakeup_error'] = str(exc)
                                wakeup.close()
                                wakeup = None
                                self.health['request_wakeup'] = 'poll'
                        else:
                            self.stop_event.wait(pause)
            finally:
                try:
                    self.close()
                finally:
                    if wakeup is not None:
                        wakeup.close()
                    for signum, handler in previous.items():
                        signal.signal(signum, handler)
                    fcntl.flock(lock, fcntl.LOCK_UN)
