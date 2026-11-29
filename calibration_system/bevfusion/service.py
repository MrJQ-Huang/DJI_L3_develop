"""Bounded real-input service; CL stays gated by explicit offline validation."""
import copy
import fcntl
import hashlib
import json
import os
from pathlib import Path
import threading
import time
import uuid

from ..bev.adapters import Inputs, SUCCESSOR_PROTOCOL, clear_claim
from ..bev.protocol import BOX_FORMAT, CLASSES, Unavailable, read_object, validate_control, validate_prediction
from ..perception.runtime.exchange import IDENTITY_FIELDS, atomic_json, read_json
from .config import BevFusionConfig, ROOT


class BevFusionService:
    def __init__(self, config=None, *, clock=time.monotonic, timer=time.perf_counter,
                 backend_factory=None, geometry_factory=None, inputs_factory=Inputs, cl_validator=None,
                 latest_successor=None):
        if latest_successor is None:
            latest_successor = os.environ.get('BEVFUSION_LATEST_SUCCESSOR') == '1'
        elif type(latest_successor) is not bool:
            raise ValueError('latest_successor_must_be_bool')
        self.latest_successor = latest_successor
        self.config = (config or BevFusionConfig()).mapped()
        self.clock, self.timer = clock, timer
        self.backend_factory, self.geometry_factory = backend_factory, geometry_factory
        self.cl_validator = cl_validator
        self.inputs = inputs_factory(self.config, clock)
        self.root = Path(self.config.runtime_dir)
        self.root.mkdir(parents=True, exist_ok=True)
        self.stop_event = threading.Event()
        self.backend = self.geometry = None
        self.backend_mode = self.failure_mode = None
        self.supported_modes = ['L']
        self.cl_validation_error = None
        self._cl_validation_key = None
        self._cl_validation_files = ()
        self._cl_valid = False
        self.geometry_hash = self.cache_key = self.cached = None
        self.failed_until, self.failure = 0., None
        self.sequence = 0
        self.worker_instance = uuid.uuid4().hex
        self._last_control = self._attempted_frame = None
        self._inference_executed = False
        self.last_frame = self.cached_claim = None
        self._claim_cleanup_pending = False

    def control(self):
        path = self.root / 'control.json'
        return validate_control(read_object(path, 64 * 1024) if path.exists() else
                                dict(version=1, enabled=False, mode='L', source='live'))

    def _base(self, control, state, reason, error=None):
        self.sequence += 1
        return dict(version=1, schema='bev-result', publication_id=uuid.uuid4().hex, sequence=self.sequence,
                    published_monotonic=self.clock(), published_unix=time.time(), state=state, reason=reason, error=error,
                    enabled=control.get('enabled', False), mode=control.get('mode', 'L'), source=control.get('source', 'live'),
                    model_id=self.config.model_id, model_ref=None, frame_id=None, control=control,
                    boxes=[], scores=[], labels=[], classes=list(CLASSES), box_format=BOX_FORMAT,
                    coordinate_frame='model_reference', units='meters,radians', axes='x_forward_y_left_z_up',
                    request=None, cloud=None, capture_timestamp=None, capture_clock_domain=None, capture_age_s=None,
                    request_age_s=None, cloud_age_s=None, input_age_s=None, projected_cam1=None,
                    provenance=dict(service='bevfusion', supported_modes=list(self.supported_modes),
                                    class_mapping={'pedestrian': 0, 'car': 2}))

    def _publish(self, result):
        # Experimental opt-in only; the default live handshake remains legacy.
        if self.latest_successor and result.get('source') == 'live':
            result['capabilities'] = dict(latest_successor=dict(
                protocol=SUCCESSOR_PROTOCOL, worker_id=self.worker_instance))
        result['published_monotonic'] = now = self.clock()
        if result.get('source') == 'live' and result.get('request') and result.get('cloud'):
            result['request_age_s'] = max(0., now - result['request']['received_monotonic'])
            result['cloud_age_s'] = max(0., now - result['cloud']['timestamp'])
            result['input_age_s'] = max(result['request_age_s'], result['cloud_age_s'])
        atomic_json(self.root / 'result.json', result, durable=False)
        status = {k: v for k, v in result.items() if k not in ('boxes', 'scores', 'labels', 'projected_cam1')}
        status.update(schema='bev-status', detection_count=len(result['boxes']),
                      worker_pid=os.getpid(), models_loaded=[self.backend_mode] if self.backend is not None else [])
        atomic_json(self.root / 'status.json', status, durable=False)
        return result

    def _reset_cache(self):
        self.cache_key = self.cached = None
        self.last_frame = self.cached_claim = None

    def _clear_claim(self):
        self._claim_cleanup_pending = not clear_claim(
            self.root, folder=Path(self.config.exchange) / 'cam1', worker_id=self.worker_instance)

    def _ensure_claim(self, claim, geometry):
        if claim is not None and (read_json(self.root / 'input-claim.json') != claim or
                                  geometry.provenance() != claim['geometry']):
            raise Unavailable('waiting_input', 'successor_claim_invalidated')

    def _release(self):
        self._clear_claim()
        backend, self.backend = self.backend, None
        self.backend_mode = None
        self._reset_cache()
        if backend is not None:
            backend.close()

    def _get_geometry(self):
        path = self.config.geometry_profile
        if not path:
            raise Unavailable('needs_geometry', 'bevfusion_ground_profile_missing')
        try:
            raw = Path(path).read_bytes()
            if len(raw) > 1024 * 1024:
                raise ValueError('geometry_profile_oversized')
            digest = hashlib.sha256(raw).hexdigest()
            if self.geometry is None or digest != self.geometry_hash:
                self._release()
                if self.geometry_factory is None:
                    from .geometry import FusionGeometry
                    self.geometry = FusionGeometry(self.config)
                else:
                    self.geometry = self.geometry_factory(self.config)
                self.geometry_hash = digest
            self.geometry.authorize()
            provenance = self.geometry.provenance()
            if not isinstance(provenance, dict) or not provenance.get('model_ref'):
                raise ValueError('geometry_model_ref_unproven')
            return self.geometry, provenance
        except Unavailable:
            self.geometry = None
            self._release()
            raise
        except (OSError, ValueError, TypeError, ImportError) as exc:
            self.geometry = None
            self._release()
            raise Unavailable('needs_geometry', 'bevfusion_geometry_invalid:' + str(exc)) from exc

    def _refresh_cl_support(self):
        """Main owns the pure CPU manifest/source/preprocess/calibration validator.

        No helper, a failed binding, or a disabled flag must never advertise CL.
        Injecting a validator permits synthetic CPU service tests without models.
        """
        self.supported_modes = ['L']
        if not self.config.cl_enabled:
            self.cl_validation_error = None
            self._cl_validation_key, self._cl_valid = None, False
            if self.backend_mode == 'CL':
                self._release()
            return
        try:
            validator = self.cl_validator
            if validator is None:
                from .cl_validation import validate_cl_qualification
                validator = validate_cl_qualification
            key = self._cl_signature(validator)
            if key == self._cl_validation_key:
                if self._cl_valid:
                    self.supported_modes.append('CL')
                return
            self._cl_valid = False
            self.cl_validation_error = None
            report = validator(self.config)
            if report is False:
                raise ValueError('CL validation refused')
            self._cl_validation_files = tuple(ROOT / entry['path'] for entry in report.get('evidence', [])) if isinstance(report, dict) else ()
            self._cl_validation_key = self._cl_signature(validator)
            self._cl_valid = True
            self.supported_modes.append('CL')
        except Exception as exc:
            self._cl_valid = False
            self.cl_validation_error = type(exc).__name__ + ':' + str(exc)
            self._cl_validation_key = self._cl_signature(validator)
            if self.backend_mode == 'CL':
                self._release()

    def _cl_signature(self, validator):
        """Stat only unchanged proof dependencies; hashes belong to admission."""
        cfg = self.config
        session = Path(cfg.calibration_session) if cfg.calibration_session else None
        if session is not None and session.is_dir():
            session = session / 'session.json'
        paths = [cfg.cl_validation_manifest, cfg.model_manifest, cfg.geometry_profile, session,
                 ROOT / 'calibration_system/bevfusion/image_input.py',
                 ROOT / 'calibration_system/bevfusion/backend.py',
                 ROOT / 'calibration_system/bevfusion/cl_validation.py', *self._cl_validation_files]
        stamps = []
        for value in paths:
            if value is None:
                continue
            path = Path(value).resolve()
            try:
                stat = path.stat()
                stamp = (stat.st_dev, stat.st_ino, stat.st_size, stat.st_mtime_ns, stat.st_ctime_ns)
            except OSError:
                stamp = None
            stamps.append((str(path), stamp))
        return (cfg.cl_enabled, cfg.cl_image_policy, id(validator), tuple(stamps))

    def _get_backend(self, control):
        mode = control['mode']
        if mode not in self.supported_modes:
            raise Unavailable('unsupported', 'bevfusion_cl_disabled_pending_validation')
        if self.backend is not None and self.backend_mode == mode:
            return False
        self._release()
        if self.failure_mode == mode and self.clock() < self.failed_until:
            raise Unavailable('model_unavailable', self.failure)
        self._publish(self._base(control, 'loading', 'loading_official_bevfusion_' + mode))
        backend = None
        try:
            if self.backend_factory is None:
                from .backend import OfficialBackend
                backend = OfficialBackend(self.config, mode=mode)
            else:
                backend = self.backend_factory(self.config, mode)
            if getattr(backend, 'mode', mode) != mode:
                raise ValueError('backend_mode_differs_from_selection')
            self.backend, self.backend_mode = backend, mode
        except Exception as exc:
            if backend is not None:
                backend.close()
            self.failure = type(exc).__name__ + ':' + str(exc)
            self.failed_until = self.clock() + self.config.retry_interval_s
            self.failure_mode = mode
            raise Unavailable('model_unavailable', self.failure) from exc
        return True

    def _still_selected(self, control):
        if self.stop_event.is_set() or self.control() != control:
            raise Unavailable('waiting_input', 'selection_changed_during_inference')

    def _validate_output(self, prediction):
        validate_prediction(prediction)
        if 1 in prediction['labels']:
            raise ValueError('official_unmapped_classes_must_not_be_called_Cyclist')
        if not isinstance(prediction.get('provenance', {}), dict):
            raise ValueError('backend_provenance_must_be_object')
        return prediction

    def _apply_prediction(self, result, prediction):
        for key in ('boxes', 'scores', 'labels', 'classes', 'box_format', 'coordinate_frame', 'units', 'axes'):
            if key in prediction:
                result[key] = copy.deepcopy(prediction[key])
        result['provenance']['backend'] = copy.deepcopy(prediction.get('provenance', {}))
        if 'native_prediction' in prediction:
            result['provenance']['native_prediction'] = copy.deepcopy(prediction['native_prediction'])
        result['provenance']['loading'] = copy.deepcopy(getattr(self.backend, 'coverage', {}))

    def _sensor(self, control):
        geometry, provenance = self._get_geometry()
        live = control['source'] == 'live'
        # Retain only the identity of the last completed input. A cache poll
        # must not decode or claim a new image/cloud and call it the old result.
        current = self.inputs.exchange.peek('cam1') if live and self.inputs.exchange is not None else None
        if (live and self.cache_key is not None and self.last_frame is not None and
                current == self.last_frame.request):
            frame = self.last_frame
        else:
            frame = self.inputs.live() if live else self.inputs.recorded(control['recorded_frame'])
        self._attempted_frame = frame
        self.inputs.ensure_current(frame)
        geometry.validate_inputs(frame.request, frame.metadata)
        if self._get_backend(control) and live:
            self._still_selected(control)
            frame = self.inputs.live()  # Never infer the snapshot taken before a cold model load.
            self._attempted_frame = frame
        self._still_selected(control)
        self.inputs.ensure_current(frame)
        geometry.authorize()
        geometry.validate_inputs(frame.request, frame.metadata)
        key = (control['mode'], frame.key, self.geometry_hash, json.dumps(provenance, sort_keys=True))
        cached = key == self.cache_key
        claim = self.cached_claim if cached else None
        if cached:
            self._ensure_claim(claim, geometry)
            prediction = self.cached
        else:
            if self.latest_successor and live:
                claim = self.inputs.claim(frame, control, self.worker_instance, geometry)
            import numpy as np
            if frame.intensity is None:
                raise Unavailable('needs_input', 'measured_intensity_missing')
            points4 = np.column_stack((frame.xyz, frame.intensity)).astype(np.float32)
            if not len(points4) or not np.isfinite(points4).all():
                raise Unavailable('needs_input', 'nonfinite_or_empty_measured_cloud')
            points5 = geometry.prepare(points4)
            if (not isinstance(points5, np.ndarray) or points5.ndim != 2 or points5.shape[1] != 5
                    or not 0 < len(points5) <= self.config.max_points or not np.isfinite(points5).all()):
                raise Unavailable('needs_input', 'geometry_must_return_finite_Nx5_points')
            self.inputs.ensure_current(frame)
            geometry.authorize()
            geometry.validate_inputs(frame.request, frame.metadata)
            self._still_selected(control)
            metadata = dict(mode=control['mode'], source=frame.source, request=copy.deepcopy(frame.request),
                            cloud=copy.deepcopy(frame.cloud_identity), geometry=provenance)
            if control['mode'] == 'CL':
                image = frame.image_bgr
                if (not isinstance(image, np.ndarray) or image.dtype != np.uint8
                        or image.shape != (frame.request['height'], frame.request['width'], 3)):
                    raise Unavailable('needs_input', 'cl_requires_original_cam1_bgr')
                self._ensure_claim(claim, geometry)
                prediction = self.backend.predict(points5, metadata=metadata, image=image, geometry=geometry)
            else:
                self._ensure_claim(claim, geometry)
                prediction = self.backend.predict(points5, metadata=metadata)
            self._inference_executed = True
            prediction = self._validate_output(prediction)
        self.inputs.ensure_current(frame)
        geometry.authorize()
        geometry.validate_inputs(frame.request, frame.metadata)
        if control['mode'] == 'CL':
            self._refresh_cl_support()
            if 'CL' not in self.supported_modes:
                raise Unavailable('unsupported', 'bevfusion_cl_disabled_pending_validation')
        projected = geometry.project_boxes(prediction['boxes'])
        self.inputs.ensure_current(frame)
        geometry.authorize()
        geometry.validate_inputs(frame.request, frame.metadata)
        self._still_selected(control)
        self._ensure_claim(claim, geometry)
        if not cached and claim is not None:
            frame.provenance['pipeline'] = dict(frame.provenance['pipeline'], ready_monotonic=self.clock())
        self.cache_key, self.cached = key, copy.deepcopy(prediction)
        self.cached_claim = claim
        if live:
            # The GUI owns its two source images; the worker needs no old pixels
            # or decoded cloud after a fully validated prediction has committed.
            frame.image_bgr = frame.xyz = frame.intensity = None
            self.last_frame = frame
        result = self._base(control, 'ready' if live else 'replay', 'inference_complete')
        self._apply_prediction(result, prediction)
        result.update({k: frame.request[k] for k in IDENTITY_FIELDS})
        result.update(request=copy.deepcopy(frame.request), cloud=copy.deepcopy(frame.cloud_identity),
                      model_ref=provenance['model_ref'], capture_timestamp=frame.request.get('captured_at'),
                      projected_cam1=projected)
        result['provenance'].update(geometry=provenance, input=copy.deepcopy(frame.provenance),
                                    prediction_cached=cached, inference_executed=True,
                                    inference_executed_this_poll=not cached,
                                    capture_age_unknown_reason='capture_clock_mapping_unproven' if live else 'recorded_clock_not_current_boot')
        if claim is not None:
            result['provenance']['pipeline'] = copy.deepcopy(frame.provenance['pipeline'])
        if not live:
            result['provenance'].update(kind='recorded_input', recording_frame=frame.provenance['recording_frame'])
        return result

    def _unavailable(self, control, state, reason, error=None):
        result = self._base(control, state, reason, error)
        frame = self._attempted_frame
        if frame is not None and control == self._last_control:
            result.update({k: frame.request[k] for k in IDENTITY_FIELDS})
            result.update(request=copy.deepcopy(frame.request), cloud=copy.deepcopy(frame.cloud_identity))
            result['provenance'].update(input=copy.deepcopy(frame.provenance),
                                        inference_executed=self._inference_executed,
                                        inference_executed_this_poll=self._inference_executed)
            if 'pipeline' in frame.provenance:
                result['provenance']['pipeline'] = copy.deepcopy(frame.provenance['pipeline'])
        return result

    def poll(self):
        started, control = self.timer(), {}
        self._attempted_frame = None
        self._inference_executed = False
        try:
            control = self.control()
            if control != self._last_control or self._claim_cleanup_pending:
                self._clear_claim()
                self._reset_cache()
                self._last_control = control
                if self._claim_cleanup_pending:
                    raise Unavailable('waiting_input', 'camera_exchange_busy')
            self._refresh_cl_support()
            if self.backend is not None and self.backend_mode != control['mode']:
                self._release()
            if self.stop_event.is_set() or not control['enabled']:
                self._release()
                self.failed_until = 0.
                result = self._base(control, 'stopped' if self.stop_event.is_set() else 'disabled', 'selection_disabled')
            elif control['mode'] not in self.supported_modes:
                self._release()
                result = self._base(control, 'unsupported', 'bevfusion_cl_disabled_pending_validation',
                                    self.cl_validation_error)
            elif control['source'] == 'replay' and control['replay_kind'] != 'recorded':
                if control['replay_kind'] != 'fixture_inference':
                    raise Unavailable('unsupported', 'golden_replay_not_a_live_model_result')
                if control['mode'] == 'CL':
                    raise Unavailable('unsupported', 'cl_requires_real_cam1_and_measured_geometry')
                self._get_backend(control)
                prediction = self._validate_output(self.backend.predict_fixture())
                self._still_selected(control)
                result = self._base(control, 'replay', 'official_demo_inference_not_live')
                self._apply_prediction(result, prediction)
                result.update(frame_id=control['fixture_id'], request=None, projected_cam1=None)
                result['provenance'].update(kind='fixture_inference', inference_executed=True,
                                            prediction_cached=False, demonstration=True)
                self._reset_cache()
            else:
                result = self._sensor(control)
            if result['state'] in ('ready', 'replay'):
                self._still_selected(control)
        except Unavailable as exc:
            self._clear_claim()
            self._reset_cache()
            current = self.control()
            if self.backend is not None and self.backend_mode != current['mode']:
                self._release()
            if not current['enabled'] or self.stop_event.is_set():
                self._release()
                result = self._base(current, 'stopped' if self.stop_event.is_set() else 'disabled', 'selection_disabled')
            else:
                result = self._unavailable(current, exc.state, exc.reason)
        except Exception as exc:
            self._clear_claim()
            self._reset_cache()
            result = self._unavailable(control, 'error', 'invalid_control_or_input', type(exc).__name__ + ':' + str(exc))
        result['timings_ms'] = dict(total=max(0., self.timer() - started) * 1000)
        return self._publish(result)

    def stop(self, *_):
        self.stop_event.set()
        self._clear_claim()

    def run(self, *, once=False):
        with (self.root / '.worker.lock').open('a+b') as lock:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            try:
                while not self.stop_event.is_set():
                    result=self.poll()
                    if once:
                        return 0
                    # poll_interval is a minimum cycle period, not an extra
                    # 100 ms delay after every already-expensive inference.
                    elapsed=max(0.,result.get('timings_ms',{}).get('total',0.)/1000.)
                    self.stop_event.wait(max(0.,self.config.poll_interval_s-elapsed))
            finally:
                self._release()
                if not once:
                    self._publish(self._base(self.control(), 'stopped', 'signal_requested'))
        return 0
