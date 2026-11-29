"""Optional front-camera BEV bridge and a small native, themed bird's-eye view.

All service commands, JSON and image transport run on the bridge thread. The
service owns status.json/result.json; the GUI owns control.json and cam1 input
under runtime/frames in the existing LatestFrameExchange format. Results echo
request identity and use the BEV service's boxes/scores/labels schema. Internal
boxes_3d entries are normalised for drawing; x forward, y left, yaw in radians.
"""

import math
import fcntl
import os
from pathlib import Path
import subprocess
import threading
import time
import uuid
import weakref

from PyQt5.QtCore import QEvent, QPointF, QRectF, QThread, Qt, pyqtSignal
from PyQt5.QtGui import QColor, QPainter, QPen, QPolygonF
from PyQt5.QtWidgets import QFrame, QHBoxLayout, QLabel, QSizePolicy, QToolButton, QVBoxLayout, QWidget

from calibration_system.integrated_calibration.core.theme import COLORS
from calibration_system.integrated_calibration.camera.frames import FrameSnapshot
from calibration_system.bev.protocol import validate_control, validate_prediction
from calibration_system.perception.runtime.exchange import (
    IDENTITY_FIELDS, LatestFrameExchange, atomic_json, read_json, validate_detections, validate_request,
)

ROOT = Path(__file__).resolve().parents[2]
TRIAL_GEOMETRY_LABEL = '试运行·安装几何初估'
DEFAULT_BEV_DISPLAY_CONFIDENCE = .30


def filter_bev_display(result, confidence=DEFAULT_BEV_DISPLAY_CONFIDENCE, classes=None):
    """Return a presentation copy; worker candidates and recording data stay raw."""
    if result is None:
        return None
    if not _finite(confidence) or not .10 <= confidence <= .95:
        raise ValueError('BEV 显示置信度须为 0.10–0.95')
    boxes = [box for box in result['boxes_3d'] if box['confidence'] >= confidence
             and (classes is None or box['label'] in classes)]
    detections = [box for box in result.get('detections', []) if box['confidence'] >= confidence
                  and (classes is None or box['label'] in classes)]
    return dict(result, boxes_3d=boxes, detections=detections,
                raw_candidate_count=result.get('raw_candidate_count', len(result['boxes_3d'])),
                displayed_candidate_count=len(boxes), display_confidence=confidence)


def bev_display_count_text(result):
    return (f'展示 {result["displayed_candidate_count"]}/{result["raw_candidate_count"]} 候选'
            f'（≥{result["display_confidence"]:.2f}）')


def concise_bev_status(detail, result=None, mode=None):
    """Present state without exposing paths, tracebacks or duplicate errors."""
    detail = str(detail)
    mode = bev_mode(result) or mode
    prefix = f'{mode} · ' if mode else ''
    if result:
        replay = result.get('source') == 'replay'
        text = prefix + ('录制回放 · 非实时 · ' if replay and
            result.get('control', {}).get('replay_kind') == 'recorded' else
            '样例回放 · 非实时 · ' if replay else '') + bev_display_count_text(result)
        if not replay and _finite(result.get('received_monotonic')):
            text += f' · {max(0, time.monotonic() - result["received_monotonic"])*1000:.0f}ms'
    else:
        states = (('切换', '模式切换中'), ('停止失败', '停止失败 · 查看详情'), ('停止', '正在停止检测'),
                  ('未启动', '检测未启动'), ('已关闭', '检测未启动'),
                  ('不可用', '检测服务不可用'), ('异常', '检测异常 · 查看详情'),
                  ('失败', '检测异常 · 查看详情'), ('failure', '检测异常 · 查看详情'),
                  ('error', '检测异常 · 查看详情'), ('missing', '检测服务不可用'), ('标定', '安装几何待确认'),
                  ('加载', '模型加载中'), ('启动', '检测启动中'),
                  ('心跳', '等待检测服务'), ('回放', '回放等待结果 · 非实时'))
        text = prefix + next((label for token, label in states if token in detail), '等待同步输入')
    return geometry_qa_text(text, result) if TRIAL_GEOMETRY_LABEL not in detail else (
        text if TRIAL_GEOMETRY_LABEL in text else TRIAL_GEOMETRY_LABEL + ' · ' + text)


def geometry_qa_text(text, *documents):
    """Keep trial geometry explicit without interpreting it as accuracy QA."""
    for document in documents:
        provenance = document.get('provenance') if isinstance(document, dict) else None
        geometry = provenance.get('geometry') if isinstance(provenance, dict) else None
        if isinstance(geometry, dict) and geometry.get('qa_status') == 'trial':
            return text if TRIAL_GEOMETRY_LABEL in text else f'{TRIAL_GEOMETRY_LABEL} · {text}'
    return text


def bev_mode(document):
    """Use reported mode, or backend loading provenance; never guess a mode."""
    if not isinstance(document, dict):
        return None
    mode = document.get('mode')
    if mode in ('L', 'CL'):
        return mode
    provenance = document.get('provenance')
    loading = provenance.get('loading') if isinstance(provenance, dict) else None
    mode = loading.get('mode') if isinstance(loading, dict) else None
    return mode if mode in ('L', 'CL') else None


def bev_mode_text(mode):
    return {'L': 'L（激光雷达）', 'CL': 'CL（相机+激光雷达）'}.get(mode, '')


def default_bev_runtime_dir():
    return Path(os.environ.get('BEV_RUNTIME', str(ROOT / 'data/bev/runtime'))).expanduser()


def default_bevfusion_runtime_dir():
    # Deliberately independent of BEV_RUNTIME and the original BEV selection.
    return ROOT / 'data/bevfusion/runtime'


def bevfusion_supported_modes(status, now=None):
    """Only the fresh independent worker may announce validated front-camera CL."""
    now = time.monotonic() if now is None else now
    if not isinstance(status, dict):
        return ('L',)
    provenance = status.get('provenance')
    if (status.get('schema') == 'bev-status' and status.get('version') == 1
            and status.get('model_id') == 'bevfusion_nuscenes'
            and status.get('state') not in ('stopped', 'error', 'unsupported', 'unavailable')
            and _fresh(status.get('published_monotonic'), now, 8.)
            and isinstance(provenance, dict) and provenance.get('service') == 'bevfusion'
            and provenance.get('supported_modes') == ['L', 'CL']):
        return ('L', 'CL')
    return ('L',)


def read_bevfusion_supported_modes(runtime_dir):
    return bevfusion_supported_modes(read_json(Path(runtime_dir) / 'status.json'))


def read_bev_mode(runtime_dir):
    """Read the existing selection without creating or repairing control files."""
    try:
        return validate_control(read_json(Path(runtime_dir) / 'control.json'))['mode']
    except (OSError, ValueError, TypeError):
        return 'L'


def _finite(value):
    try:
        return type(value) in (int, float) and math.isfinite(value)
    except OverflowError:
        return False


def _fresh(value, now, max_age):
    return _finite(value) and 0 <= now - value <= max_age


def _live_fresh(result, source, now, max_age):
    """Age both original inputs at use time; publication age is insufficient."""
    cloud = result.get('cloud')
    request = result.get('request')
    return (result.get('source') == 'live' and isinstance(request, dict) and
            request.get('clock_domain') == 'host_monotonic' and
            isinstance(cloud, dict) and cloud.get('clock_domain') == 'host_monotonic' and
            cloud.get('full_resolution') is True and
            _fresh(source.received_monotonic, now, max_age) and
            _fresh(cloud.get('timestamp'), now, max_age))


def _normalise_scene(result):
    validate_prediction(result)
    if result.get('axes') != 'x_forward_y_left_z_up' or result.get('units') != 'meters,radians':
        raise ValueError('BEV 坐标轴或单位无效')
    boxes = [dict(center=[b[0], b[1], b[2] + b[5]/2], size=b[3:6], yaw=b[6],
                  label=result['classes'][label], confidence=score)
             for b, score, label in zip(result['boxes'], result['scores'], result['labels'])]
    return dict(result, boxes_3d=boxes, detections=[])


def _normalise_replay_scene(result, selection):
    kind = selection['replay_kind']
    provenance = result.get('provenance')
    if kind == 'recorded':
        request = result.get('request')
        recording = provenance.get('recording_frame') if isinstance(provenance, dict) else None
        if (not isinstance(provenance, dict) or provenance.get('kind') != 'recorded_input' or
                provenance.get('inference_executed') is not True or not isinstance(recording, str) or
                not recording):
            raise ValueError('BEV 录制回放来源或文件身份无效')
        # Validate the original offline identity without aging its receive time
        # against this boot. Only publication freshness applies to replay.
        validate_request(request, now=None)
        if (request['camera'] != 'cam1' or any(result.get(k) != request[k] for k in IDENTITY_FIELDS) or
                result.get('capture_timestamp') != request.get('captured_at')):
            raise ValueError('BEV 录制回放原帧身份无效')
        # Retain request/cloud/projection metadata for offline provenance, but
        # never turn even a valid recorded projection into live detections.
        return _normalise_scene(result)
    expected = {'fixture_inference': ('fixture_inference', True), 'golden': ('golden_reference', False)}
    if (kind not in expected or not isinstance(provenance, dict) or
            provenance.get('kind') != expected[kind][0] or
            provenance.get('inference_executed') is not expected[kind][1] or
            result.get('frame_id') != selection['fixture_id'] or result.get('request') is not None or
            result.get('projected_cam1') is not None):
        raise ValueError('BEV 回放来源、fixture 身份或推理标记无效')
    return _normalise_scene(result)


def _normalise_result(result, request):
    echoed = result.get('request') if isinstance(result, dict) else None
    if not isinstance(echoed, dict) or any(echoed.get(k) != request[k] for k in IDENTITY_FIELDS):
        return None
    if result.get('error'):
        raise ValueError(str(result['error'])[:200])
    scene = _normalise_scene(result)
    boxes = scene['boxes_3d']
    detections = []
    projection = result.get('projected_cam1')
    if projection is not None:
        if (not isinstance(projection, dict) or projection.get('camera') != 'cam1' or
                projection.get('orientation') != 'raw' or
                any(projection.get(k) != request[k] for k in ('serial', 'width', 'height')) or
                not isinstance(projection.get('boxes'), list) or len(projection['boxes']) > 50):
            raise ValueError('BEV 前视投影身份无效')
        for projected in projection['boxes']:
            if not isinstance(projected, dict):
                raise ValueError('BEV 前视投影格式无效')
            index, uv = projected.get('box_index'), projected.get('corners_uv')
            if (type(index) is not int or not 0 <= index < len(boxes) or
                    not isinstance(uv, list) or len(uv) != 8 or any(
                        not isinstance(p, list) or len(p) != 2 or not all(_finite(v) for v in p) for p in uv)):
                raise ValueError('BEV 前视投影坐标无效')
            x1 = max(0., min(p[0] for p in uv))
            y1 = max(0., min(p[1] for p in uv))
            x2 = min(float(request['width']), max(p[0] for p in uv))
            y2 = min(float(request['height']), max(p[1] for p in uv))
            if x1 < x2 and y1 < y2:
                box = boxes[index]
                detections.append(dict(bbox_xyxy=[x1, y1, x2, y2], class_id=result['labels'][index],
                    label=box['label'], confidence=box['confidence'], track_id=None, distance_m=None,
                    position_m=None, lidar_id=None, distance_quality={}))
    validate_detections(detections, request['width'], request['height'])
    return dict(scene, **{k: request[k] for k in IDENTITY_FIELDS},
                boxes_3d=boxes, detections=detections)


class BevBridge(QThread):
    """One pending cam1 request, one retained source image, bounded service I/O."""

    result_ready = pyqtSignal()

    def __init__(self, parent=None, runtime_dir=None, max_age_s=1.0, manage_script=None,
                 supported_modes=('L', 'CL'), display_classes=None, heartbeat_modes=False):
        super().__init__(parent)
        self.runtime_dir = Path(runtime_dir) if runtime_dir is not None else default_bev_runtime_dir()
        self.manage_script = Path(manage_script) if manage_script is not None else ROOT / 'scripts/bev/manage.sh'
        self.supported_modes = tuple(supported_modes)
        self._heartbeat_modes = heartbeat_modes
        if not self.supported_modes or any(mode not in ('L', 'CL') for mode in self.supported_modes):
            raise ValueError('无效的 BEV 支持模式')
        self._display_classes = tuple(display_classes) if display_classes is not None else None
        self.max_age_s = max_age_s
        self._display_confidence = DEFAULT_BEV_DISPLAY_CONFIDENCE
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._wake = threading.Event()
        self._successor_worker = None
        self._source_slots = {}
        self._successor_epoch = None
        self._successor_sent = None
        self._successor_exchange = None
        self._successor_reset_pending = False
        self._delivered_request = None
        self._offer_key = self._offered_monotonic = None
        self._offered_identity = None
        self._offered_received_monotonic = None
        self._camera_source_set = False
        self._camera_source = None
        self._snapshot = None
        self._output = None
        self._scene = None
        self._revision = 0
        self._settings_revision = 0
        self._pending_mode = None
        self._mode_request_id = 0
        self._selection_mode = None
        self._status = 'BEV 启动中；仅前视 CAM 01'
        self._status_context = None
        self._epoch = uuid.uuid4().hex
        self.shutdown_error = None

    @property
    def _snapshot(self):
        value = self._snapshot_value
        if isinstance(value, tuple):
            image = value[0]()
            return FrameSnapshot(value[1], value[2], image, value[3], value[4], value[5], value[6]) if image is not None else None
        return value

    @_snapshot.setter
    def _snapshot(self, value):
        # GUI raw-frame storage owns pixels; the SDK replaces FrameSnapshot
        # wrappers sooner than the GUI offers them. Retain identity metadata,
        # weakly reference only pixels, and never infer disconnect from GC.
        self._snapshot_value = ((weakref.ref(value.image), value.serial, value.generation,
                                 value.info, value.host_unix_ns, value.received_monotonic, value.settings)
                                if value is not None and self._successor_worker else value)

    def _offer_snapshot_locked(self, snapshot):
        identity = (snapshot.serial, snapshot.generation) if snapshot is not None else None
        if (snapshot is not None and identity == self._offered_identity and
                self._offered_received_monotonic is not None and
                snapshot.received_monotonic < self._offered_received_monotonic):
            return  # A delayed offer cannot replace a newer capture.
        if snapshot is None or self._offered_identity is None or identity != self._offered_identity:
            self._output = None
            if self._successor_worker:
                self._source_slots.clear()
        self._snapshot = snapshot
        self._offered_identity = identity
        self._offered_received_monotonic = snapshot.received_monotonic if snapshot is not None else None
        key = (snapshot.serial, snapshot.key) if snapshot is not None else None
        if key != self._offer_key:
            self._offer_key, self._offered_monotonic = key, time.monotonic()

    def set_camera_source(self, worker):
        """GUI-safe binding only: no worker reads, SDK, Qt calls or filesystem I/O.

        None explicitly disconnects the direct source; legacy offer() remains
        available to callers that have never opted into worker binding.
        """
        with self._lock:
            if self._camera_source_set and (
                    (worker is None and self._camera_source is None) or
                    (worker is not None and self._camera_source is not None and self._camera_source() is worker)):
                return
            wake = self._wake
            reference = weakref.ref(worker, lambda _: wake.set()) if worker is not None else None
            self._camera_source_set, self._camera_source = True, reference
            self._revision += 1
            self._offer_snapshot_locked(None)
            if self._successor_worker:
                self._successor_reset_pending = True
        self._wake.set()

    def _camera_source_current_locked(self, snapshot):
        if not self._camera_source_set:
            return True
        worker = self._camera_source() if self._camera_source is not None else None
        try:
            return (worker is not None and worker.active is True and not getattr(worker, 'stopping', False) and
                    type(worker.generation) is int and worker.generation == snapshot.generation and
                    worker.serial == snapshot.serial)
        except (AttributeError, RuntimeError):
            return False

    def _refresh_camera_source(self):
        """Bridge thread: read the worker's owned latest slot, never its SDK."""
        with self._lock:
            if not self._camera_source_set or self._stop.is_set():
                return
            reference = self._camera_source
            revision = self._revision
        worker = reference() if reference is not None else None
        snapshot = None
        try:
            if worker is not None and worker.active is True and not getattr(worker, 'stopping', False):
                identity = worker.serial, worker.generation
                candidate = worker.latest_frame()  # Thread-safe in-memory read outside our lock.
                if (isinstance(candidate, FrameSnapshot) and worker.active is True and not getattr(worker, 'stopping', False) and
                        identity == (worker.serial, worker.generation) == (candidate.serial, candidate.generation) and
                        isinstance(candidate.serial, str) and candidate.serial and
                        type(candidate.generation) is int and type(worker.generation) is int and
                        isinstance(candidate.info, dict) and 'frame_number' in candidate.info and
                        not candidate.info.get('lost_packets', 0) and
                        type(candidate.host_unix_ns) is int and candidate.host_unix_ns > 0 and
                        _fresh(candidate.received_monotonic, time.monotonic(), self.max_age_s)):
                    import numpy as np
                    image = candidate.image
                    if (isinstance(image, np.ndarray) and image.dtype == np.uint8 and
                            image.ndim == 3 and image.shape[2] == 3 and image.size):
                        snapshot = candidate
        except Exception:
            snapshot = None  # A dead/replaced worker never leaves an old image eligible.
        with self._lock:
            if reference is not self._camera_source or revision != self._revision or self._stop.is_set():
                return  # Binding/settings changed during the read; don't repopulate it.
            if snapshot is not None and not self._camera_source_current_locked(snapshot):
                snapshot = None
            identity = (snapshot.serial, snapshot.generation) if snapshot is not None else None
            if identity != self._offered_identity:
                self._revision += 1  # Reject in-flight results even if the same identity later returns.
                if self._successor_worker:
                    self._successor_reset_pending = True
            self._offer_snapshot_locked(snapshot)

    def offer(self, frames):
        with self._lock:
            if not self._camera_source_set:
                self._offer_snapshot_locked(frames.get('cam1'))
        self._wake.set()

    def latest(self, camera, snapshot):
        with self._lock:
            if camera != 'cam1' or snapshot is None or self._output is None or self._stop.is_set():
                return None
            result, image, source, revision = self._output
            if (source.serial != snapshot.serial or source.generation != snapshot.generation or
                    not self._camera_source_current_locked(source) or
                    revision != self._revision or
                    not _live_fresh(result, source, time.monotonic(), self.max_age_s)):
                return None
            first_delivery = self._delivered_request != result['request']['request_id']
            self._delivered_request = result['request']['request_id']
            if first_delivery and self._successor_worker:
                self._wake.set()  # Release the previous slot without another fixed poll delay.
            return filter_bev_display(result, self._display_confidence, self._display_classes), image

    def set_display_confidence(self, confidence):
        if not _finite(confidence) or not .10 <= confidence <= .95:
            raise ValueError('BEV 显示置信度须为 0.10–0.95')
        with self._lock:
            self._display_confidence = confidence

    def set_mode(self, mode):
        """Queue IPC for run(); invalidate old work before returning to the GUI."""
        if mode not in ('L', 'CL'):
            raise ValueError('BEV 模式须为 L 或 CL')
        self._check_supported_mode(mode)
        with self._lock:
            if self._stop.is_set():
                return
            self._mode_request_id += 1
            self._pending_mode = (mode, self._mode_request_id)
            self._revision += 1
            self._output = self._scene = None
            self._source_slots.clear()
            self._status = 'BEV：模式切换中，等待新结果'
        self._wake.set()

    def require_settings_revision(self, revision):
        # Calibration changes invalidate in-flight work and displayed overlays.
        with self._lock:
            if revision > self._settings_revision:
                self._settings_revision = revision
                self._revision = max(revision, self._revision + 1)
                self._output = None
                self._scene = None
                self._source_slots.clear()
        self._wake.set()

    def scene_result(self):
        """Replay has no live camera identity and must never enter latest()."""
        with self._lock:
            if self._stop.is_set() or self._scene is None:
                return None
            result, revision = self._scene
            if revision != self._revision or not _fresh(result['published_monotonic'], time.monotonic(), 8.):
                return None
            return filter_bev_display(result, self._display_confidence, self._display_classes)

    def status_text(self):
        with self._lock:
            mode = self._current_mode()
            text = f'模式 {bev_mode_text(mode)} · {self._status}' if mode else self._status
            now = time.monotonic()
            result = None
            if self._output and _live_fresh(self._output[0], self._output[2], now, self.max_age_s):
                result = self._output[0]
            elif self._output:
                text = text.replace('已有匹配结果', '等待匹配原帧的三维结果')
            elif self._scene and _fresh(self._scene[0]['published_monotonic'], now, 8.):
                result = self._scene[0]
            if result is not None:
                text += ' · ' + bev_display_count_text(filter_bev_display(result, self._display_confidence, self._display_classes))
            return self._geometry_qa_text(text)

    def current_mode(self):
        with self._lock:
            return self._current_mode()

    def available_modes(self):
        if not self._heartbeat_modes:
            return self.supported_modes
        with self._lock:
            status = self._status_context
        # Initial selection is checked before the bridge starts. Subsequent
        # checks use the worker-thread heartbeat cache, with its original age.
        return (bevfusion_supported_modes(status) if status is not None else
                read_bevfusion_supported_modes(self.runtime_dir))

    def _current_mode(self):
        # Caller holds _lock. Prefer the displayed result over a later heartbeat.
        if self._pending_mode:
            return self._pending_mode[0]
        now = time.monotonic()
        if self._output and _live_fresh(self._output[0], self._output[2], now, self.max_age_s):
            mode = bev_mode(self._output[0])
            if mode:
                return mode
        if self._scene and _fresh(self._scene[0]['published_monotonic'], now, 8.):
            mode = bev_mode(self._scene[0])
            if mode:
                return mode
        return self._selection_mode or bev_mode(self._status_context)

    def annotate_geometry(self, text):
        """Also mark the raw cam1 waiting strip before a matched result exists."""
        with self._lock:
            return self._geometry_qa_text(text)

    def _geometry_qa_text(self, text):
        # Caller holds _lock; only fresh displayed results contribute QA marks.
        documents = [self._status_context]
        now = time.monotonic()
        if self._output and _live_fresh(self._output[0], self._output[2], now, self.max_age_s):
            documents.append(self._output[0])
        if self._scene and _fresh(self._scene[0]['published_monotonic'], now, 8.):
            documents.append(self._scene[0])
        return geometry_qa_text(text, *documents)

    def _retain_transient_output(self, status, selection, heartbeat):
        """Keep a validated source until first paint during a mailbox retry.

        Retry status belongs to a newer acquisition, not to the retained result.
        Identity, selection and original camera/cloud ages still gate every use.
        """
        from calibration_system.bev.adapters import SUCCESSOR_PROTOCOL
        capability = status.get('capabilities', {}).get('latest_successor', {})
        if (not heartbeat or not self._heartbeat_modes or not self._successor_worker or
                status.get('state') != 'waiting_input' or status.get('reason') not in (
                    'camera_exchange_busy', 'no_time_matched_complete_cloud',
                    'cam1_request_missing_or_superseded', 'successor_superseded_before_claim',
                    'cloud_slot_overwritten_or_corrupt') or status.get('error') or
                status.get('source') != 'live' or status.get('enabled') is not True or
                status.get('control') != selection or capability != dict(
                    protocol=SUCCESSOR_PROTOCOL, worker_id=self._successor_worker)):
            return False
        with self._lock:
            if self._stop.is_set() or self._pending_mode or self._output is None:
                return False
            result, _, source, revision = self._output
            return (revision == self._revision and result.get('control') == selection and
                    self._offered_identity == (source.serial, source.generation) and
                    _live_fresh(result, source, time.monotonic(), self.max_age_s))

    def _set_status(self, text, clear=False):
        with self._lock:
            self._status = text
            if clear:
                self._output = None
                self._scene = None

    def stop(self):
        self._stop.set()
        self._wake.set()
        with self._lock:
            self._camera_source = None
            self._snapshot = self._output = None
            self._scene = None
            self._source_slots.clear()

    def _reset_successor(self, exchange):
        """Bridge-thread cleanup only; GUI invalidation itself stays memory-only."""
        from calibration_system.bev.adapters import clear_claim
        cleared = clear_claim(self.runtime_dir, folder=exchange.folder('cam1'), producer_id=self._epoch)
        current = exchange.peek('cam1')
        if current and current.get('pipeline', {}).get('producer_id') == self._epoch:
            cleared = self._withdraw(exchange, current) and cleared
        with self._lock:
            self._source_slots.clear()
            self._output = None
            self._successor_epoch = None
            self._successor_reset_pending = not cleared

    def _successor_step(self, exchange, selection, status):
        """Opt-in: claimed active source plus one replaceable waiting source."""
        from calibration_system.bev.adapters import SUCCESSOR_PROTOCOL, SuccessorExchange, clear_claim
        from calibration_system.bev.protocol import Unavailable
        now = time.monotonic()
        with self._lock:
            snapshot, revision = self._snapshot, self._revision
            identity = self._offered_identity
            epoch = (self._successor_worker, repr(selection), revision,
                     identity)
            previous_epoch = self._successor_epoch
        if previous_epoch != epoch:
            self._reset_successor(exchange)
            self._successor_epoch = epoch
        if identity is None or not selection['enabled'] or selection['source'] != 'live':
            return
        claim = read_json(self.runtime_dir/'input-claim.json') or {}
        current = exchange.peek('cam1')
        now = time.monotonic()  # Reader may be preempted while a newer claim is published.
        if (current and current.get('pipeline', {}).get('producer_id') == self._epoch and
                not _fresh(current.get('received_monotonic'), now, self.max_age_s)):
            self._withdraw(exchange, current)
            if claim.get('request') == current:
                clear_claim(self.runtime_dir, folder=exchange.folder('cam1'), producer_id=self._epoch,
                            claim_id=claim.get('claim_id'))
        active = None
        with self._lock:
            for key, slot in list(self._source_slots.items()):
                if not _fresh(slot['source'].received_monotonic, now, self.max_age_s):
                    self._source_slots.pop(key)
                    if self._output and self._output[0]['request']['request_id'] == key:
                        self._output = None
            requested = claim.get('request', {})
            key = requested.get('request_id') if isinstance(requested, dict) else None
            slot = self._source_slots.get(key)
            if (slot and claim.get('version') == 1 and claim.get('protocol') == SUCCESSOR_PROTOCOL and
                    claim.get('worker_id') == self._successor_worker and claim.get('producer_id') == self._epoch and
                    claim.get('state') == 'active' and claim.get('control') == selection and
                    requested == slot['request'] and isinstance(claim.get('claim_id'), str) and
                    _fresh(claim.get('claimed_monotonic'), now, self.max_age_s)):
                slot['claim'] = claim
                active = key
            slots = dict(self._source_slots)
        # A previous claimed result must match its retained original image,
        # even when the current IPC request is already a successor.
        result = read_json(self.runtime_dir/'result.json')
        confirmed = read_json(self.runtime_dir/'status.json') or {}
        echoed = result.get('request') if isinstance(result, dict) else None
        key = echoed.get('request_id') if isinstance(echoed, dict) else None
        slot = slots.get(key)
        committed = (slot and slot.get('claim') and result.get('schema') == 'bev-result' and
            result.get('version') == 1 and result.get('state') == 'ready' and result.get('source') == 'live' and
            result.get('enabled') is True and result.get('mode') == selection['mode'] and not result.get('error') and
            result.get('publication_id') and result['publication_id'] == status.get('publication_id') == confirmed.get('publication_id') and
            result.get('control') == selection and echoed == slot['request'] and
            result.get('cloud') == slot['claim']['cloud'] and
            result.get('provenance', {}).get('geometry') == slot['claim']['geometry'] and
            result.get('provenance', {}).get('pipeline', {}).get('claim_id') == slot['claim']['claim_id'] and
            _fresh(result.get('published_monotonic'), time.monotonic(), 8.))
        if committed:
            normalised = _normalise_result(result, slot['request'])
            notify = False
            with self._lock:
                if (normalised is not None and not self._stop.is_set() and
                        revision == self._revision == slot['revision'] and
                        self._offered_identity == (slot['source'].serial, slot['source'].generation) and
                        _live_fresh(normalised, slot['source'], time.monotonic(), self.max_age_s) and
                        (self._output is None or self._output[0]['request']['request_id'] != key) and
                        self._delivered_request != key):
                    self._output = (normalised, slot['source'].image, slot['source'], revision)
                    notify = True
            if notify:
                self.result_ready.emit()
                return  # Give the queued GUI handler a chance before retiring its source slot.
        failed = status.get('request')
        if status.get('state') not in ('ready', 'loading') and isinstance(failed, dict) and status.get('control') == selection:
            with self._lock:
                slot = self._source_slots.get(failed.get('request_id'))
                if slot and failed == slot['request']:
                    self._source_slots.pop(failed['request_id'])
        with self._lock:
            snapshot, revision = self._snapshot, self._revision
            if (snapshot is None or self._stop.is_set() or self._pending_mode or revision != epoch[2] or
                    (snapshot.serial, snapshot.key) == self._successor_sent or
                    not _fresh(snapshot.received_monotonic, time.monotonic(), min(.5, self.max_age_s))):
                return
            # When the next claim has advanced, keep an accepted previous
            # source until latest() delivered it (or its original age expires).
            if (self._output and self._output[0]['request']['request_id'] != active and
                    self._delivered_request != self._output[0]['request']['request_id'] and
                    _live_fresh(self._output[0], self._output[2], now, self.max_age_s)):
                return
            offered = self._offered_monotonic
        current = exchange.peek('cam1')
        if current is not None and claim.get('request') == current and active != current.get('request_id'):
            return  # A token alone never authorizes evicting a claim we could not bind/retain.
        if current and current.get('pipeline', {}).get('producer_id') != self._epoch:
            if not _finite(current.get('received_monotonic')) or now-current['received_monotonic'] <= self.max_age_s:
                return  # Preserve any still-valid foreign input; expired IPC can be replaced normally.
        if self._successor_exchange is None:
            self._successor_exchange = SuccessorExchange(exchange.root, max_age_s=self.max_age_s,
                                                         clock=lambda: time.monotonic())

        def current_epoch():
            with self._lock:
                return (not self._stop.is_set() and not self._pending_mode and self._revision == revision and
                        self._offered_identity == (snapshot.serial, snapshot.generation))

        try:
            request = self._successor_exchange.publish_latest(snapshot.image, runtime=self.runtime_dir,
                selection=selection, worker_id=self._successor_worker, producer_id=self._epoch,
                expected=current, claim_id=claim.get('claim_id'), offered_monotonic=offered,
                is_current=current_epoch, camera='cam1', serial=snapshot.serial,
                generation=f'{self._epoch}:{snapshot.generation}', frame_id=str(snapshot.frame_number),
                received_monotonic=snapshot.received_monotonic, captured_at=snapshot.host_unix_ns/1e9)
        except Unavailable:
            return  # Claim or selection won the commit lock; retry latest on next wake.
        except ValueError as exc:
            if str(exc) not in ('Stale or future frame timestamp', 'Frame timestamp must increase for each camera'):
                raise
            return
        with self._lock:
            self._successor_sent = snapshot.serial, snapshot.key
            if (self._stop.is_set() or self._pending_mode or revision != self._revision or
                    self._offered_identity != (snapshot.serial, snapshot.generation)):
                self._successor_reset_pending = True
                return  # A GUI invalidation during publication cannot repopulate stale slots.
            # Keep only the currently claimed source, replacing every unclaimed
            # successor. No FIFO, futures, copied candidate or third retained slot.
            self._source_slots = {key: slot for key, slot in self._source_slots.items() if key == active}
            if self._output and self._output[0]['request']['request_id'] not in self._source_slots:
                self._output = None
            self._source_slots[request['request_id']] = dict(request=request, source=snapshot, revision=revision)
            assert len(self._source_slots) <= 2

    def _manage(self, action):
        # GUI start validates the host supervisor heartbeat/control; stop only
        # disables detection. The original launcher owns `manage.sh up` and the
        # idle host service. Never invoke Docker, up/down or device commands.
        if action not in ('start', 'stop'):
            raise ValueError('GUI 仅支持 BEV start/stop 控制')
        if not Path('/.dockerenv').exists():
            # The host script's start can call up(). A GUI running on the host
            # must stay a file-IPC client too; control is already written by
            # run()/finally and only the idle supervisor heartbeat is checked.
            if action == 'start':
                status = read_json(self.runtime_dir / 'status.json') or {}
                if (status.get('version') != 1 or status.get('schema') != 'bev-status' or
                        status.get('state') == 'stopped' or
                        not _fresh(status.get('published_monotonic'), time.monotonic(), 8.)):
                    raise RuntimeError('BEV 服务未运行；请通过原桌面入口启动宿主服务')
            return
        environment = dict(os.environ, BEV_RUNTIME=str(self.runtime_dir.resolve()))
        if self.manage_script == ROOT / 'scripts/bevfusion/manage.sh':
            environment['BEVFUSION_RUNTIME'] = str(self.runtime_dir.resolve())
        process = subprocess.Popen(['bash', str(self.manage_script), action], cwd=str(ROOT),
                                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                                   env=environment)
        try:
            # stop may spend 30 seconds waiting for a fresh disabled/no-models
            # acknowledgment; allow process startup and cleanup on top of that.
            code = process.wait(timeout=60 if action == 'start' else 40)
        except subprocess.TimeoutExpired:
            process.terminate()
            try:
                process.wait(timeout=2)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
            raise RuntimeError(f'BEV {action} 超时；请查看服务日志')
        if code:
            raise RuntimeError(f'BEV {action} 失败（退出码 {code}）；请查看服务日志')

    def _control(self, enabled):
        self.runtime_dir.mkdir(parents=True, exist_ok=True)
        # Share the manager/CLI read-modify-write lock. Atomic JSON replacement
        # alone cannot protect a source selection against a concurrent writer.
        with (self.runtime_dir / 'manager.lock').open('a') as lock:
            fcntl.flock(lock, fcntl.LOCK_EX)
            path = self.runtime_dir / 'control.json'
            control = read_json(path)
            if control is None:
                if path.exists():
                    raise ValueError('BEV 控制文件无效；未自动切换数据源')
                control = dict(version=1, enabled=False, mode='L', source='live')
            validate_control(control)
            with self._lock:
                pending_mode = self._pending_mode if enabled is not False else None
                if pending_mode:
                    # A mode change must supersede even an existing CLI revision.
                    self._revision = max(self._revision, control.get('revision', 0) + 1)
                revision = self._revision
            if pending_mode:
                control = dict(control, mode=pending_mode[0])
            if enabled is not False:
                self._check_supported_mode(control['mode'])
            if enabled is not None:
                control = dict(control, enabled=enabled)
            atomic_json(path, dict(control, revision=revision), durable=False)
            with self._lock:
                self._selection_mode = control['mode']
                if pending_mode is not None and self._pending_mode == pending_mode:
                    self._pending_mode = None
        return revision

    def _check_supported_mode(self, mode):
        modes = self.available_modes()
        if mode not in modes:
            raise ValueError(f'当前检测方案尚未适配或验证 {mode}，仅支持 {" / ".join(modes)}')

    @staticmethod
    def _withdraw(exchange, request):
        """Withdraw only our immutable request; never wait on a busy reader."""
        if exchange is None or request is None:
            return True
        try:
            with (exchange.folder('cam1') / '.lock').open('a+b') as lock:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
                if exchange.peek('cam1') == request:
                    exchange.request_path('cam1').unlink(missing_ok=True)
                    exchange.result_path('cam1').unlink(missing_ok=True)
                    (exchange.root / request['image_path']).unlink(missing_ok=True)
            return True
        except (BlockingIOError, OSError):
            return False

    def run(self):
        exchange = request = pending = None
        published = None
        sent = None
        published_at = 0.
        last_selection = None
        control_written = start_attempted = False
        try:
            if self._stop.is_set():
                return
            if not self.manage_script.is_file():
                raise RuntimeError(f'BEV 环境不可用：缺少管理脚本 {self.manage_script}')
            if self.runtime_dir.exists() and self.runtime_dir.stat().st_uid != os.geteuid():
                raise PermissionError('BEV 运行目录与 GUI 用户不一致')
            control_revision = self._control(True)
            control_written = True
            if self._stop.is_set():
                return
            start_attempted = True
            self._manage('start')
            exchange = LatestFrameExchange(self.runtime_dir / 'frames', max_age_s=self.max_age_s)
            while not self._stop.is_set():
                self._wake.wait(.05)
                self._wake.clear()
                if self._stop.is_set():
                    break
                self._refresh_camera_source()
                if self._successor_reset_pending:
                    self._reset_successor(exchange)
                    if self._successor_reset_pending:
                        continue
                status = read_json(self.runtime_dir / 'status.json') or {}
                now = time.monotonic()
                heartbeat = (status.get('version') == 1 and status.get('schema') == 'bev-status' and
                             _fresh(status.get('published_monotonic'), now, 8.))
                with self._lock:
                    self._status_context = status if heartbeat else None
                with self._lock:
                    change_mode = self._pending_mode is not None
                if change_mode:
                    control_revision = self._control(None)
                    if self._successor_worker:
                        self._reset_successor(exchange)
                    if self._withdraw(exchange, published):
                        published = None
                    request = pending = None
                    continue
                now = time.monotonic()
                selection = validate_control(read_json(self.runtime_dir / 'control.json'))
                self._check_supported_mode(selection['mode'])
                if selection != last_selection:
                    if self._successor_worker:
                        self._reset_successor(exchange)
                    with self._lock:
                        self._output = self._scene = None
                        self._selection_mode = selection['mode']
                    request = pending = None
                    if self._withdraw(exchange, published):
                        published = None
                    last_selection = selection
                healthy = (heartbeat and status.get('state') == 'ready' and status.get('source') == 'live' and
                           selection['source'] == 'live' and selection['enabled'] and
                           status.get('mode') == selection['mode'] and status.get('enabled') is True and not status.get('error'))
                replay_state = 'ready' if selection['replay_kind'] == 'recorded' else 'replay'
                replay = (heartbeat and status.get('state') == replay_state and status.get('source') == 'replay' and
                          selection['source'] == 'replay' and selection['enabled'] and
                          status.get('mode') == selection['mode'] and status.get('enabled') is True and not status.get('error'))
                if not healthy:
                    state = status.get('state', 'unknown')
                    error = status.get('error') or status.get('reason')
                    detail = {
                        'starting': '启动中', 'stopped': '服务未运行',
                        'unavailable': '环境不可用', 'error': '服务异常',
                        'needs_geometry': '待确认模型坐标与标定', 'waiting_input': '等待同步输入',
                        'needs_input': '输入数据不满足推理条件', 'loading': '模型加载中',
                        'model_unavailable': '模型环境不可用', 'disabled': '服务检测已关闭',
                    }.get(state, '等待有效服务心跳')
                    if error:
                        detail += ' · ' + str(error)[:200]
                    if not heartbeat:
                        detail = '等待有效服务心跳（未运行或心跳过期）'
                    elif status.get('source') == 'replay' or state == 'replay':
                        control = status.get('control') or {}
                        if control.get('replay_kind') == 'recorded':
                            detail = f'录制数据回放 · {control.get("recorded_frame", "未知")} · 历史时间戳 · 未叠加实时相机'
                        else:
                            fixture = control.get('fixture_id') or status.get('frame_id') or '未知'
                            detail = f'回放 / fixture {fixture} · 未叠加实时相机'
                    if not replay or self.scene_result() is None:
                        self._set_status('BEV：' + detail,
                            clear=not replay and not self._retain_transient_output(status, selection, heartbeat))
                with self._lock:
                    snapshot, revision = self._snapshot, self._revision
                if revision != control_revision:
                    control_revision = self._control(None)  # A revision must not undo an explicit CLI disable.
                    if self._successor_worker:
                        self._reset_successor(exchange)
                    if self._withdraw(exchange, published):
                        published = None
                    request = pending = None
                    continue  # Read back the actual CLI selection and revision together.
                from calibration_system.bev.adapters import SUCCESSOR_PROTOCOL
                capability = status.get('capabilities', {}).get('latest_successor', {})
                worker = (capability.get('worker_id') if heartbeat and selection['enabled'] and
                          selection['source'] == 'live' and capability.get('protocol') == SUCCESSOR_PROTOCOL else None)
                if not isinstance(worker, str) or not worker:
                    worker = None
                if worker != self._successor_worker:
                    candidate = self._snapshot
                    if self._successor_worker:
                        self._reset_successor(exchange)
                    if worker and self._withdraw(exchange, published):
                        published = None
                        request = pending = None
                    with self._lock:
                        self._successor_worker = worker
                        self._snapshot = candidate  # Weak candidate only in opt-in mode.
                    candidate = source = output = None
                    if worker:
                        self._successor_sent = sent
                if worker:
                    snapshot = None  # Do not retain an extra candidate in the outer loop.
                    self._successor_step(exchange, selection, status)
                    continue
                # A consumed result still leaves its IPC request on disk for
                # cached service publications. Expiry retires that request too.
                if published and not _fresh(published['received_monotonic'], now, self.max_age_s):
                    if self._withdraw(exchange, published):
                        published = None
                if pending and (snapshot is None or snapshot.serial != pending[0].serial or
                                snapshot.generation != pending[0].generation or revision != pending[1] or
                                not _fresh(pending[0].received_monotonic, now, self.max_age_s)):
                    if self._withdraw(exchange, published):
                        published = None
                    request = pending = None
                # A failed publication that echoes this exact request/control is
                # an acknowledgment, not a reason to hold the slot until 1s.
                failed_request = status.get('request')
                failed = (request is not None and heartbeat and status.get('state') not in ('ready', 'loading') and
                          isinstance(failed_request, dict) and
                          all(failed_request.get(k) == request[k] for k in IDENTITY_FIELDS) and
                          isinstance(status.get('control'), dict) and validate_control(status['control']) == selection)
                loading = (heartbeat and status.get('state') == 'loading' and
                           status.get('source') == 'live' and status.get('mode') == selection['mode'] and
                           status.get('enabled') is True and isinstance(status.get('control'), dict) and
                           validate_control(status['control']) == selection)
                if failed:
                    if self._withdraw(exchange, published):
                        published = None
                    request = pending = None
                if (request and healthy) or replay:
                    result = read_json(self.runtime_dir / 'result.json')
                    confirmed_status = read_json(self.runtime_dir / 'status.json') or {}
                    committed = (result and result.get('schema') == 'bev-result' and
                        result.get('version') == 1 and result.get('publication_id') and
                        result.get('publication_id') == status.get('publication_id') and
                        result.get('publication_id') == confirmed_status.get('publication_id') and
                        result.get('state') == (replay_state if replay else 'ready') and
                        result.get('source') == selection['source'] and
                        result.get('enabled') is True and result.get('mode') == selection['mode'] and
                        isinstance(result.get('control'), dict) and
                        validate_control(result['control']) == selection and
                        _fresh(result.get('published_monotonic'), time.monotonic(), 8.))
                    if replay:
                        normalised = _normalise_replay_scene(result, selection) if committed else None
                        with self._lock:
                            self._output = None
                            if normalised is not None and not self._stop.is_set() and revision == self._revision:
                                self._scene = (normalised, revision)
                        if normalised is not None:
                            if selection['replay_kind'] == 'recorded':
                                label = f'录制数据回放 · {selection["recorded_frame"]} · 原帧 {normalised["frame_id"]} · 历史时间戳'
                            else:
                                kind_label = 'fixture 推理回放' if selection['replay_kind'] == 'fixture_inference' else 'golden 参考回放（非本地推理）'
                                label = f'{kind_label} · {selection["fixture_id"]}'
                            self._set_status(f'BEV：{label} · {selection["mode"]} · 未叠加实时相机')
                        continue
                    normalised = _normalise_result(result, request) if committed else None
                    if normalised is not None:
                        source, requested_revision = pending
                        output_committed = False
                        with self._lock:
                            current = self._snapshot
                            if (not self._stop.is_set() and current is not None and
                                    current.serial == source.serial and current.generation == source.generation and
                                    requested_revision == self._revision and
                                    _live_fresh(normalised, source, time.monotonic(), self.max_age_s)):
                                self._output = (normalised, source.image, source, requested_revision)
                                output_committed = True
                        request = pending = None
                        if output_committed:
                            # Notify only once per accepted request, outside the
                            # lock. The queued GUI refresh rechecks both ages.
                            self.result_ready.emit()
                if snapshot is None and healthy:
                    self._set_status('BEV 服务在线 · 等待前视 CAM 01 原始图像', clear=True)
                elif healthy:
                    with self._lock:
                        output = self._output
                    self._set_status('BEV 服务在线 · ' + ('已有匹配结果' if output and
                        _live_fresh(output[0], output[2], time.monotonic(), self.max_age_s) else
                        '等待匹配原帧的三维结果'))
                # Result/status I/O can overlap many captures. Re-read the
                # latest slot here, while retaining the old source for overlays.
                self._refresh_camera_source()
                with self._lock:
                    snapshot, revision = self._snapshot, self._revision
                    switching = self._pending_mode is not None or revision != control_revision
                refresh_loading = loading and time.monotonic() - published_at >= .1
                if ((request is None or refresh_loading) and snapshot is not None and not switching and
                        selection['enabled'] and selection['source'] == 'live' and
                        (snapshot.serial, snapshot.key) != sent and
                        _fresh(snapshot.received_monotonic, time.monotonic(), min(.5, self.max_age_s))):
                    if self._stop.is_set():
                        break
                    try:
                        request = exchange.publish(snapshot.image, camera='cam1', serial=snapshot.serial,
                            generation=f'{self._epoch}:{snapshot.generation}', frame_id=str(snapshot.frame_number),
                            received_monotonic=snapshot.received_monotonic,
                            captured_at=snapshot.host_unix_ns / 1e9)
                    except ValueError as exc:
                        if str(exc) not in ('Stale or future frame timestamp', 'Frame timestamp must increase for each camera'):
                            raise
                        # A slow encode/lock can exhaust this capture's original
                        # deadline. Drop it once and wait for a new capture.
                        sent = snapshot.serial, snapshot.key
                        continue
                    with self._lock:
                        current = self._snapshot
                        invalidated = (self._stop.is_set() or self._pending_mode or revision != self._revision or
                                       current is None or not self._camera_source_current_locked(snapshot) or
                                       (current.serial, current.generation) != (snapshot.serial, snapshot.generation))
                    if invalidated:
                        # Serialization runs without the GUI lock. A disconnect
                        # during that work must not commit a pending old source.
                        published = request
                        if self._withdraw(exchange, published):
                            published = None
                        request = pending = None
                        continue
                    published = request
                    published_at = time.monotonic()
                    pending = snapshot, revision
                    # Revision changes invalidate pending results, but cannot
                    # republish the same immutable frame/timestamp. Wait for a
                    # new capture after a settings change.
                    sent = snapshot.serial, snapshot.key
        except Exception as exc:
            self._set_status('BEV 不可用：' + str(exc)[:220], clear=True)
        finally:
            if exchange is not None and self._successor_worker:
                self._reset_successor(exchange)
            # Remove input before potentially slow manager/model shutdown. The
            # GUI thread only signals stop; no IPC or subprocess runs there.
            self._withdraw(exchange, published)
            if control_written:
                try:
                    self._control(False)
                except Exception as exc:
                    self.shutdown_error = 'BEV 停止控制失败：' + str(exc)[:160]
                    self._set_status(self.shutdown_error, clear=True)
            if start_attempted:
                try:
                    self._manage('stop')
                except Exception as exc:
                    self.shutdown_error = 'BEV 停止失败：' + str(exc)[:160]
                    self._set_status(self.shutdown_error, clear=True)
            self._withdraw(exchange, published)  # Retry cleanup after a busy reader.


class _BevCanvas(QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.boxes = []
        self.context_label = 'CAM 01'
        self.setMinimumSize(0, 70)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        painter.fillRect(self.rect(), QColor(COLORS['canvas']))
        area = QRectF(self.rect()).adjusted(28, 16, -8, -18)
        if area.width() <= 0 or area.height() <= 0:
            return
        scale = min(area.width() / 40., area.height() / 60.)
        origin = QPointF(area.center().x(), area.bottom())

        def point(x, y):
            return QPointF(origin.x() - y * scale, origin.y() - x * scale)

        painter.setPen(QPen(QColor(COLORS['plot_grid']), 1))
        for x in range(0, 61, 10):
            painter.drawLine(point(x, -20), point(x, 20))
        for y in range(-20, 21, 10):
            painter.drawLine(point(0, y), point(60, y))
        painter.setPen(QColor(COLORS['muted']))
        painter.drawText(4, 13, '前方 x ↑ · 米')
        painter.drawText(4, self.height() - 3, f'左 y ←     {self.context_label}     0–60 m')
        painter.save()
        painter.setClipRect(area)
        painter.setPen(QPen(QColor(COLORS['primary']), 1.5))
        painter.setBrush(QColor(36, 87, 230, 30))
        for box in self.boxes:
            x, y, _ = box['center']
            length, width, _ = box['size']
            angle = box['yaw']
            c, s = math.cos(angle), math.sin(angle)
            corners = [point(x + dx*c - dy*s, y + dx*s + dy*c)
                       for dx, dy in ((-length/2, -width/2), (length/2, -width/2),
                                      (length/2, width/2), (-length/2, width/2))]
            painter.drawPolygon(QPolygonF(corners))
            painter.drawLine(point(x, y), point(x + length/2*c, y + length/2*s))
        painter.restore()


class BevView(QFrame):
    """Collapsed by default so the camera wall keeps the available height."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setObjectName('bevView')
        self.setMinimumSize(0, 0)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(6, 4, 6, 4)
        layout.setSpacing(4)
        header = QHBoxLayout()
        self._header = header
        self._shared_toolbar = False
        self.expansion_toggle = QToolButton(self)
        self.expansion_toggle.setObjectName('unboundPreviewToggle')
        self.expansion_toggle.setText('BEV 结果 · CAM 01')
        self.expansion_toggle.setToolButtonStyle(Qt.ToolButtonTextBesideIcon)
        self.expansion_toggle.setCheckable(True)
        self.expansion_toggle.setToolTip('展开顶视图与三维目标信息；收起可增加相机预览空间')
        header.addWidget(self.expansion_toggle)
        self.state_label = QLabel(self)
        self.state_label.setObjectName('matrixSummary')
        self.state_label.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        header.addWidget(self.state_label, 1)
        layout.addLayout(header)
        self.content = QWidget(self)
        content_layout = QHBoxLayout(self.content)
        content_layout.setContentsMargins(0, 0, 0, 0)
        self.canvas = _BevCanvas(self)
        content_layout.addWidget(self.canvas, 1)
        self.summary = QLabel(self)
        self.summary.setObjectName('matrixSummary')
        self.summary.setWordWrap(True)
        self.summary.setMinimumWidth(0)
        self.summary.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Ignored)
        content_layout.addWidget(self.summary, 2)
        layout.addWidget(self.content)
        self.expansion_toggle.toggled.connect(self.set_expanded)
        self.set_expanded(False)
        self.result = None
        self.set_result(None, 'BEV 检测未启动 · 仅前视 CAM 01')

    def use_shared_toolbar(self):
        """Overview owns the expansion action and the sole visible status."""
        self._shared_toolbar = True
        self._header.removeWidget(self.expansion_toggle)
        self._header.removeWidget(self.state_label)
        self.layout().removeItem(self._header)
        self.state_label.hide()
        self.layout().setContentsMargins(0, 0, 0, 0)
        self.set_result(self.result, self.state_label.toolTip())
        self._fit_height()

    def set_expanded(self, expanded):
        self.content.setVisible(bool(expanded))
        self.expansion_toggle.setArrowType(Qt.DownArrow if expanded else Qt.RightArrow)
        if self.expansion_toggle.isChecked() != bool(expanded):
            self.expansion_toggle.setChecked(bool(expanded))
        self._fit_height()

    def _fit_height(self):
        height = self.window().height()
        self.content.setFixedHeight(240 if height >= 900 else 140 if height >= 720 else 90)
        self.layout().invalidate()
        self.setFixedHeight(self.layout().sizeHint().height())

    def resizeEvent(self, event):
        super().resizeEvent(event)
        self._fit_height()

    def showEvent(self, event):
        super().showEvent(event)
        window = self.window()
        previous = getattr(self, '_observed_window', None)
        if previous is not window:
            if previous is not None:
                previous.removeEventFilter(self)
            self._observed_window = window
            window.installEventFilter(self)
        self._fit_height()

    def eventFilter(self, watched, event):
        if watched is getattr(self, '_observed_window', None) and event.type() == QEvent.Resize:
            self._fit_height()
        return super().eventFilter(watched, event)

    def set_result(self, result, status, mode=None, display_confidence=DEFAULT_BEV_DISPLAY_CONFIDENCE):
        result = filter_bev_display(result, display_confidence)
        self.result = result
        boxes = result['boxes_3d'] if result else []
        self.canvas.boxes = boxes
        replay = result is not None and result.get('source') == 'replay'
        recorded = replay and result.get('control', {}).get('replay_kind') == 'recorded'
        replay_identity = f'{"录制帧" if recorded else "fixture"} {result["frame_id"]}' if replay else ''
        mode = bev_mode(result) or (mode if mode in ('L', 'CL') else None)
        mode_suffix = f' · {mode}' if mode else ''
        self.canvas.context_label = (replay_identity if replay else 'CAM 01') + mode_suffix
        compact_mode = f'·{mode}' if mode else ''
        heading = f'BEV回放{compact_mode}·{replay_identity}' if replay else f'BEV结果{compact_mode}·CAM01'
        self.expansion_toggle.setText(heading)
        status = geometry_qa_text(str(status), result)
        title = 'BEV 三维场景 · 回放（非车辆实时感知）' if replay else 'BEV 三维检测 · 仅前视 CAM 01'
        if mode:
            title += f' · 模式 {bev_mode_text(mode)}'
        # The heading carries the trial qualification; keep the detail line
        # readable while retaining the complete status in the tooltip.
        title = geometry_qa_text(title, result)
        detail_status = status.replace(TRIAL_GEOMETRY_LABEL + ' · ', '', 1) if TRIAL_GEOMETRY_LABEL in title else status
        lines = [title, detail_status]
        if result:
            lines.append(f'{bev_display_count_text(result)} · {replay_identity if replay else "原帧 " + result["frame_id"]}')
            for box in boxes[:3]:
                x, y, z = box['center']
                lines.append(f'{box["label"]} {box["confidence"]:.0%} · ({x:.1f}, {y:.1f}, {z:.1f}) m')
        else:
            lines.append('暂无有效三维结果')
        text = '\n'.join(lines)
        evidence = '\n'.join([lines[0], status, *lines[2:]])
        self.state_label.setText(concise_bev_status(status, result, mode))
        self.state_label.setToolTip(evidence)
        self.summary.setText('轮廓：候选框 · 短线：朝向\n前方 ↑ · 左方 ← · 单位：米'
                             if self._shared_toolbar else text)
        self.summary.setToolTip(evidence)
        self.canvas.setToolTip(evidence)
        self.expansion_toggle.setToolTip('展开 / 收起顶视图\n' + evidence)
        self.canvas.update()
