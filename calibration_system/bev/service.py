"""Latest-input polling service, independent of GUI, drivers and device ownership."""
import copy
from contextlib import contextmanager
import fcntl
import os
from pathlib import Path
import threading
import time
import uuid

from ..perception.runtime.exchange import IDENTITY_FIELDS, atomic_json, read_json
from .bundle import Bundle
from .config import BevConfig
from .protocol import BOX_FORMAT, CLASSES, Unavailable, read_object, validate_control, validate_prediction


STAGES = ("get_geometry", "load_input", "prepare", "backend_init", "predict", "post_validation")


class BevService:
    def __init__(self, config=None, *, clock=time.monotonic, backend_factory=None, session=None, timer=time.perf_counter,
                 latest_successor=None):
        self.config = (config or BevConfig()).mapped()
        self.clock, self.backend_factory, self.session = clock, backend_factory, session
        self.root = Path(self.config.runtime_dir)
        self.root.mkdir(parents=True, exist_ok=True)
        self.bundle = Bundle(self.config)
        self.stop_event = threading.Event()
        self.backends, self.backend_failures = {}, {}
        self.geometry, self.inputs = None, None
        self.last_frame, self.last_prediction, self.last_key = None, None, None
        self.sequence = 0
        self._owner = None
        self._last_control = None
        self._attempted_frame = None
        self._inference_executed = False
        self._enabled = False
        self._fixture_cache = None
        # Explicit constructor selection wins, then an environment override
        # (including0), then typed config. Default remains off.
        if latest_successor is not None:
            self.latest_successor = latest_successor is True
        elif 'BEV_LATEST_SUCCESSOR' in os.environ:
            self.latest_successor = os.environ['BEV_LATEST_SUCCESSOR'] == '1'
        else:
            self.latest_successor = self.config.latest_successor
        self.worker_instance = uuid.uuid4().hex
        self.timer = timer
        self._reset_timings()

    def _reset_timings(self):
        self._timings = dict.fromkeys(STAGES)
        self._timing_start = self.timer()
        self._active_stage = self._failed_stage = None
        self._timing_context = dict(prediction_cached=False, backend_initialized=False)

    @contextmanager
    def _stage(self, name):
        started, previous = self.timer(), self._active_stage
        self._active_stage = name
        try:
            yield
        except BaseException:
            self._failed_stage = self._failed_stage or name
            raise
        finally:
            elapsed = max(0., self.timer() - started) * 1000
            self._timings[name] = (self._timings.get(name) or 0.) + elapsed
            self._active_stage = previous

    def control(self):
        path = self.root / "control.json"
        if not path.exists():
            return validate_control(dict(version=1, enabled=False, mode="L", source="live"))
        return validate_control(read_object(path, 64 * 1024))

    def _base(self, control, state, reason, error=None):
        self.sequence += 1
        return dict(version=1, schema="bev-result", publication_id=uuid.uuid4().hex, sequence=self.sequence,
                    published_monotonic=self.clock(), published_unix=time.time(), state=state, error=error, reason=reason,
                    enabled=control.get("enabled", False), mode=control.get("mode"), source=control.get("source", "live"),
                    model_id=self.config.model_id, model_ref=None, frame_id=None,
                    capture_timestamp=None, capture_clock_domain=None, capture_age_s=None,
                    request_age_s=None, cloud_age_s=None, input_age_s=None,
                    request=None, cloud=None, control=control, boxes=[], scores=[], labels=[], classes=list(CLASSES),
                    box_format=BOX_FORMAT, coordinate_frame="model_reference", units="meters,radians",
                    axes="x_forward_y_left_z_up", projected_cam1=None, provenance={})

    def _publish(self, result):
        if self.latest_successor:
            from .adapters import SUCCESSOR_PROTOCOL
            result['capabilities'] = dict(latest_successor=dict(
                protocol=SUCCESSOR_PROTOCOL, worker_id=self.worker_instance))
            pipeline = result.get('provenance', {}).get('pipeline')
            if pipeline is not None and result.get('state') == 'ready':
                result['provenance'] = dict(result['provenance'],
                    pipeline=dict(pipeline, ready_monotonic=pipeline.get('ready_monotonic', self.clock())))
        timings = dict(self._timings, total=max(0., self.timer() - self._timing_start) * 1000)
        result.update(timings_ms=timings, timing_active_stage=self._active_stage,
                      timing_failed_stage=self._failed_stage)
        result["provenance"] = dict(result.get("provenance", {}), timings_ms=dict(timings),
                                    timing_context=dict(self._timing_context),
                                    timing_scope="Service wall time; predict includes backend synchronization; excludes final publication, capture and GUI")
        if result.get("source") == "live":
            now = self.clock()
            request, cloud = result.get("request") or {}, result.get("cloud") or {}
            if request.get("clock_domain") == "host_monotonic":
                result["request_age_s"] = max(0., now - request["received_monotonic"])
            if cloud.get("clock_domain") == "host_monotonic":
                result["cloud_age_s"] = max(0., now - cloud["timestamp"])
            ages = [result.get(k) for k in ("request_age_s", "cloud_age_s") if result.get(k) is not None]
            result["input_age_s"] = max(ages) if ages else None
        # Each file is atomic; publication_id is the two-file commit check.
        atomic_json(self.root / "result.json", result, durable=False)
        status = {k: v for k, v in result.items() if k not in ("boxes", "scores", "labels", "projected_cam1")}
        status.update(schema="bev-status", detection_count=len(result["boxes"]),
                      models_loaded=list(self.backends), worker_pid=__import__("os").getpid())
        atomic_json(self.root / "status.json", status, durable=False)
        return result

    def _get_geometry(self):
        from .geometry import Geometry
        if self.geometry is None:
            try:
                # Geometry's constructor already performs current pair authorization.
                self.geometry = Geometry(self.config, self.session)
            except Unavailable:
                raise
            except (OSError, ValueError, KeyError, TypeError) as exc:
                raise Unavailable("needs_geometry", "invalid_geometry_profile:" + str(exc)) from exc
        else:
            try:
                # authorize() itself checks current(), including all signatures.
                self.geometry.authorize()
            except Unavailable as exc:
                if exc.reason == "geometry_or_session_stale":
                    self.geometry = None
                    self.last_key = None
                    if getattr(self.config, 'model_adapter_manifest', None):
                        # Unlike the generic source weights, a local learned
                        # adapter is bound to the evaluated calibration. Never
                        # carry it into a new geometry without revalidation.
                        self._release_models()
                        self.backend_failures.clear()
                raise
        return self.geometry

    def _get_backend(self, mode):
        if mode in self.backends:
            return self.backends[mode]
        failure = self.backend_failures.get(mode)
        if failure and self.clock() < failure[0]:
            raise Unavailable("model_unavailable", failure[1])
        # Release the preceding mode before allocating another GPU model.
        self._release_models()
        try:
            self._publish(self._base(self._last_control or {}, "loading", "loading_model_" + mode))
            if self.backend_factory is None:
                from .backend import BundleBackend
                backend = BundleBackend(self.config, mode)
            else:
                backend = self.backend_factory(self.config, mode)
        except Exception as exc:
            reason = type(exc).__name__ + ":" + str(exc)
            self.backend_failures[mode] = (self.clock() + self.config.retry_interval_s, reason)
            raise Unavailable("model_unavailable", reason) from exc
        self.backends[mode] = backend
        self._timing_context["backend_initialized"] = True
        return backend

    def _release_models(self):
        self._clear_claim()
        backends = list(self.backends.values())
        self.backends.clear()
        self._fixture_cache = None
        for backend in backends:
            close = getattr(backend, "close", None)
            if close is not None:
                close()

    def _clear_claim(self):
        if self.latest_successor:
            from .adapters import clear_claim
            clear_claim(self.root, folder=Path(self.config.exchange)/'cam1', worker_id=self.worker_instance)

    def _fixture_result(self, control):
        with self._stage("load_input"):
            path, provenance = self.bundle.fixture(control["fixture_id"], self.config)
        key = (control["mode"], control["fixture_id"], provenance["verified_files"])
        if self._fixture_cache is None or self._fixture_cache[0] != key:
            with self._stage("backend_init"):
                backend = self._get_backend(control["mode"])
            with self._stage("predict"):
                prediction = backend.predict_fixture(path)
            self._inference_executed = True
            with self._stage("post_validation"):
                prediction = validate_prediction(prediction)
            provenance.update(inference_executed=True, loading=getattr(backend, "coverage", None))
            self._fixture_cache = (key, prediction, provenance)
        else:
            self._timing_context["prediction_cached"] = True
        _, prediction, provenance = self._fixture_cache
        result = self._base(control, "replay", "fixture_inference_complete")
        result.update(copy.deepcopy(prediction))
        result.update(frame_id=control["fixture_id"], model_ref="vod_training_reference", provenance=provenance)
        return result

    def _sensor_result(self, control):
        from .adapters import Inputs
        from .backend import prepare_frame
        with self._stage("get_geometry"):
            geometry = self._get_geometry()
        backend = self.backends.get(control["mode"])
        if control["source"] == "live" and backend is None:
            # Cold initialization can outlast the entire live freshness budget.
            # Authorize geometry first, then load before taking a live snapshot.
            with self._stage("backend_init"):
                backend = self._get_backend(control["mode"])
            if self.stop_event.is_set() or self.control() != control:
                # poll() publishes the current stop/selection state; do not read
                # or infer another frame for a selection changed during loading.
                return self._base(control, "waiting_input", "selection_changed_during_initialization")
        with self._stage("load_input"):
            if self.inputs is None:
                self.inputs = Inputs(self.config, self.clock)
            if control["source"] == "live":
                current = self.inputs.exchange.peek("cam1") if self.inputs.exchange is not None else None
                if (self.last_frame is not None and self.last_frame.source == "live" and current == self.last_frame.request):
                    frame = self.last_frame
                    self.inputs.ensure_current(frame)
                else:
                    frame = self.inputs.live()
            else:
                frame = self.inputs.recorded(control["recorded_frame"])
        self._attempted_frame = frame
        key = (control["mode"], frame.key, geometry.digest)
        fresh_prediction = key != self.last_key
        claim = None
        if fresh_prediction:
            if self.latest_successor and frame.source == 'live':
                claim = self.inputs.claim(frame, control, self.worker_instance, geometry)
            with self._stage("prepare"):
                # prepare_frame performs the full input identity + pair gate.
                prepared = prepare_frame(frame, geometry, control["mode"])
            if backend is None:
                with self._stage("backend_init"):
                    backend = self._get_backend(control["mode"])
            with self._stage("prepare"):
                # Decoding/preparation may itself use up the remaining budget.
                self.inputs.ensure_current(frame)
                if claim is not None:
                    geometry.authorize()
                if claim is not None and (self.stop_event.is_set() or self.control() != control or
                        read_json(self.root/'input-claim.json') != claim):
                    raise Unavailable('waiting_input', 'successor_claim_invalidated_before_predict')
            with self._stage("predict"):
                prediction = backend.predict(prepared, frame, geometry)
            self._inference_executed = True
            with self._stage("post_validation"):
                prediction = validate_prediction(prediction)
            provenance = dict(frame.provenance, geometry=geometry.provenance(), inference_executed=True,
                              input_point_count=prepared["input_point_count"], model_point_count=prepared["model_point_count"],
                              loading=getattr(backend, "coverage", None))
        else:
            with self._stage("prepare"):
                geometry.validate_inputs(frame.request, frame.metadata)
            self._timing_context["prediction_cached"] = True
            prediction, provenance = self.last_prediction
        with self._stage("post_validation"):
            self.inputs.ensure_current(frame)
            # project_boxes authorizes the pair/current evidence even for no boxes.
            projected = geometry.project_boxes(prediction["boxes"])
            self.inputs.ensure_current(frame)
        if fresh_prediction:
            if claim is not None:
                provenance['pipeline'] = dict(provenance['pipeline'], ready_monotonic=self.clock())
            # Commit only after post-inference freshness AND geometry checks.
            # Retain identity only, never an old decoded cloud/image.
            frame.image_bgr, frame.xyz, frame.intensity = None, None, None
            self.last_frame, self.last_prediction, self.last_key = frame, (prediction, provenance), key
        result = self._base(control, "ready", "inference_complete")
        result.update(copy.deepcopy(prediction))
        result.update({k: frame.request[k] for k in IDENTITY_FIELDS})
        result.update(model_ref=geometry.profile["model_ref"], frame_id=frame.request["frame_id"],
                      capture_timestamp=frame.request.get("captured_at"), capture_clock_domain=None,
                      capture_age_s=None, request=frame.request, cloud=frame.cloud_identity, provenance=provenance,
                      projected_cam1=projected)
        if frame.source == "live":
            result["input_age_s"] = max(0., self.clock() - min(frame.request["received_monotonic"], frame.metadata["timestamp"]))
        # captured_at is source-supplied; its clock/age is not inferred from host
        # receive timestamps. A capture age needs a proven clock mapping.
        result["provenance"] = dict(provenance, capture_age_unknown_reason=(
            "capture_clock_mapping_unproven" if frame.source == "live" else "recorded_clock_not_current_boot"))
        return result

    def _unavailable(self, control, state, reason, error=None):
        result = self._base(control, state, reason, error)
        frame = self._attempted_frame
        if frame is not None:
            result.update({k: frame.request[k] for k in IDENTITY_FIELDS})
            result.update(request=frame.request, cloud=frame.cloud_identity,
                          capture_timestamp=frame.request.get("captured_at"),
                          provenance=dict(frame.provenance, inference_executed=self._inference_executed))
            with self._stage("error_reporting"):
                if self.geometry is not None and self.geometry.current():
                    result["model_ref"] = self.geometry.profile["model_ref"]
                    result["provenance"]["geometry"] = self.geometry.provenance()
        return self._publish(result)

    def poll(self):
        self._reset_timings()
        control = {}
        self._attempted_frame = None
        self._inference_executed = False
        try:
            control = self.control()
            if control != self._last_control:
                self._clear_claim()
                self.last_key, self.last_frame, self.last_prediction = None, None, None
                self._last_control = control
            if not control["enabled"]:
                if self._enabled:
                    self._release_models()
                    self.backend_failures.clear()
                self._enabled = False
                self.last_key, self.last_frame, self.last_prediction = None, None, None
                return self._publish(self._base(control, "disabled", "selection_disabled"))
            self._enabled = True
            if control["source"] == "replay" and control["replay_kind"] == "golden":
                with self._stage("load_input"):
                    prediction, provenance = self.bundle.golden(control["fixture_id"], control["mode"])
                result = self._base(control, "replay", "golden_reference_replay")
                result.update(prediction)
                result.update(frame_id=control["fixture_id"], model_ref="vod_training_reference",
                              provenance=provenance)
            elif control["source"] == "replay" and control["replay_kind"] == "fixture_inference":
                result = self._fixture_result(control)
            else:
                result = self._sensor_result(control)
            if self.stop_event.is_set():
                self._clear_claim()
                return self._publish(self._base(control, "stopped", "signal_requested"))
            if self.control() != control:
                self._clear_claim()
                self.last_key, self.last_frame, self.last_prediction = None, None, None
                return self._publish(self._base(self.control(), "waiting_input", "selection_changed_during_inference"))
            return self._publish(result)
        except Unavailable as exc:
            self._clear_claim()
            self.last_key, self.last_frame, self.last_prediction = None, None, None
            return self._unavailable(control, exc.state, exc.reason)
        except Exception as exc:
            self._clear_claim()
            self.last_key, self.last_frame, self.last_prediction = None, None, None
            return self._unavailable(control, "error", "invalid_control_or_input", type(exc).__name__ + ":" + str(exc))

    def stop(self, *_):
        self.stop_event.set()

    def run(self, *, once=False):
        with (self.root / ".worker.lock").open("a+b") as owner:
            # Another worker must never overwrite the active worker's outputs.
            fcntl.flock(owner, fcntl.LOCK_EX | fcntl.LOCK_NB)
            self._owner = owner
            try:
                self._publish(self._base(dict(enabled=False, mode="L", source="live"), "disabled", "service_initialized"))
                while not self.stop_event.is_set():
                    result = self.poll()
                    if once:
                        return 0
                    fresh_live_prediction = (
                        result.get("state") == "ready" and result.get("source") == "live"
                        and result.get("enabled") is True and self._inference_executed
                        and not self._timing_context["prediction_cached"])
                    # Useful live inference already limits the loop rate. Poll
                    # the latest mailbox immediately; a repeated frame hits the
                    # cache on the next poll and restores the interruptible wait.
                    if not fresh_live_prediction:
                        self.stop_event.wait(self.config.poll_interval_s)
            finally:
                self._owner = None
                self._release_models()
                if not once:
                    self._reset_timings()
                    self._publish(self._base(self._last_control or {}, "stopped", "signal_requested"))
        return 0
