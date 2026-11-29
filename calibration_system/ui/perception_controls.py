"""Optional inference bridge: SDK-free, ML-free, bounded background I/O."""
import os
from pathlib import Path
import threading
import time
import uuid
import weakref
from collections import deque

from PyQt5.QtCore import QThread
from PyQt5.QtWidgets import (QCheckBox, QDialog, QDialogButtonBox, QDoubleSpinBox,
                            QFormLayout, QLabel, QLineEdit, QVBoxLayout)

from calibration_system.perception.runtime.exchange import CAMERAS, LatestFrameExchange, read_json

ROOT = Path(__file__).resolve().parents[2]
RESULT_FPS_WINDOW_S = 3.0


class _ResultRate:
    """Distinct accepted requests per fixed trailing window, including silence."""
    def __init__(self):
        self.samples = deque(maxlen=1024)
        self.last_request = None

    def record(self, request_id, now):
        if request_id != self.last_request:
            self.samples.append(now)
            self.last_request = request_id
        return self.fps(now)

    def fps(self, now):
        while self.samples and self.samples[0] <= now - RESULT_FPS_WINDOW_S:
            self.samples.popleft()
        return len(self.samples) / RESULT_FPS_WINDOW_S


def default_runtime_dir():
    return Path(os.environ.get('PERCEPTION_RUNTIME', str(ROOT / 'data/perception/runtime'))).expanduser()


def _distance_block_reason(snapshot):
    """Fail closed until capture geometry can be carried and checked by fusion.

    An absent/failed SDK setting is unknown, not proof of its default. The
    capture reader provides bool mirror flags and int factors, including
    successful enum fallbacks. Keep vision available, but never certify a raw
    image from dimensions alone.
    Compute this once at publication, using the result's original snapshot.
    """
    settings = snapshot.settings
    defaults = dict(OffsetX=0, OffsetY=0, ReverseX=False, ReverseY=False,
                    BinningHorizontal=1, BinningVertical=1,
                    DecimationHorizontal=1, DecimationVertical=1)
    if not isinstance(settings, dict) or any(key not in settings for key in defaults):
        return 'camera_geometry_unknown'
    for key in defaults:
        value = settings[key]
        if key.startswith('Reverse'):
            if type(value) not in (bool, int) or value not in (0, 1):
                return 'camera_geometry_invalid'
        elif type(value) is not int:
            return 'camera_geometry_invalid'
    if any(settings[key] != default for key, default in defaults.items()):
        return 'camera_geometry_unsupported'
    for key, actual in (('Width', snapshot.image.shape[1]), ('Height', snapshot.image.shape[0])):
        if key in settings:
            if type(settings[key]) is not int:
                return 'camera_geometry_invalid'
            if settings[key] != actual:
                return 'camera_geometry_unsupported'
    return None


class PerceptionBridge(QThread):
    """Ten latest-frame mailboxes, with one published request per camera.

    New captures replace only the candidate, never a valid pending request.
    Round-robin publication resumes after completion, expiry or identity reset.
    Workers may batch cameras but must return each original request identity;
    no worker acknowledgement or transport schema change is required.
    """
    def __init__(self, parent=None, runtime_dir=None, max_age_s=1.0, interval_s=0.0, *, pipeline_profile=None):
        super().__init__(parent)
        self.runtime_dir = Path(runtime_dir).expanduser() if runtime_dir is not None else default_runtime_dir()
        self.max_age_s = max_age_s
        self.interval_s = interval_s
        from calibration_system.perception.runtime.pipeline import read_profile, validate_profile
        self.pipeline_profile = (read_profile(self.runtime_dir) if pipeline_profile is None
                                 else validate_profile(pipeline_profile))
        self._lock = threading.Lock()
        self._inputs = {}
        self._source_refs = {}
        self._outputs = {}
        self._stop = threading.Event()
        self._wake = threading.Event()
        self._status = '检测未启动'
        self._epoch = uuid.uuid4().hex
        self._rates = {}
        self._min_settings_revision = 0
        from calibration_system.perception.runtime.settings import read_settings
        try:
            settings = read_settings(self.runtime_dir)
            if settings:
                self._min_settings_revision = settings['revision']
        except ValueError:
            pass  # The worker reports a malformed document and keeps valid state.

    def offer(self, frames):
        # FrameSnapshot contains immutable producer-owned images. Keep references,
        # never call SDK or encode/copy full images on the GUI thread.
        sources = {}
        if self.pipeline_profile['direct_sources']:
            # Called by the owning GUI: copy worker references only. SDK and
            # image work stay on their existing owner/background threads.
            provider = getattr(self.parent(), '_camera_workers', None)
            workers = provider() if callable(provider) else {}
            for camera, shot in frames.items():
                if camera not in CAMERAS:
                    continue
                worker = workers.get(shot.serial)
                if worker is not None:
                    try:
                        sources[camera] = (weakref.ref(worker), shot.serial, shot.generation)
                    except TypeError:
                        pass
        with self._lock:
            frames = {camera: frames[camera] for camera in CAMERAS if camera in frames}
            for camera in self._inputs.keys() | self._outputs.keys() | self._rates.keys():
                previous = self._inputs.get(camera)
                current = frames.get(camera)
                if (current is None or (previous is not None and
                        (current.serial != previous.serial or current.generation != previous.generation))):
                    self._outputs.pop(camera, None)
                    self._rates.pop(camera, None)
            self._inputs = frames
            self._source_refs = sources
        self._wake.set()

    def _refresh_inputs(self, camera=None):
        """Late-bind a complete original snapshot without touching SDK or Qt."""
        with self._lock:
            bindings = [(c, b) for c, b in self._source_refs.items() if camera is None or c == camera]
        for name, binding in bindings:
            reference, serial, generation = binding
            worker = reference()
            shot = None
            if (worker is not None and getattr(worker, 'active', False)
                    and not getattr(worker, 'stopping', False)
                    and worker.serial == serial and worker.generation == generation):
                shot = worker.latest_frame()
                if (shot is not None and (shot.serial != serial or shot.generation != generation
                        or not 0 <= time.monotonic() - shot.received_monotonic <= min(.5, self.max_age_s))):
                    shot = None
            with self._lock:
                if self._stop.is_set() or self._source_refs.get(name) != binding:
                    continue
                if shot is None:
                    self._inputs.pop(name, None)
                    self._outputs.pop(name, None)
                    self._rates.pop(name, None)
                else:
                    previous = self._inputs.get(name)
                    if previous is None or shot.received_monotonic >= previous.received_monotonic:
                        self._inputs[name] = shot

    def require_settings_revision(self, revision):
        with self._lock:
            self._min_settings_revision = max(self._min_settings_revision, revision)
            self._outputs.clear()
            self._rates.clear()

    def latest(self, camera, snapshot):
        with self._lock:
            value = self._outputs.get(camera)
            if value is None:
                return None
            result, image, key = value
            binding = self._source_refs.get(camera)
            if binding:
                worker = binding[0]()
                if (worker is None or not getattr(worker, 'active', False)
                        or getattr(worker, 'stopping', False)
                        or worker.serial != binding[1] or worker.generation != binding[2]):
                    return None
            now = time.monotonic()
            if (snapshot is None or key[0] != snapshot.generation or
                    result['serial'] != snapshot.serial or
                    (self._min_settings_revision and result.get('settings_revision', -1) < self._min_settings_revision) or
                    not 0 <= now - result['received_monotonic'] <= self.max_age_s):
                return None
            rate = self._rates.get(camera)
            return dict(result, display_fps=rate.fps(now) if rate else 0.), image

    def status_text(self):
        with self._lock:
            return self._status

    def stop(self):
        self._stop.set()
        self._wake.set()
        with self._lock:
            self._inputs.clear()
            self._source_refs.clear()
            self._outputs.clear()

    def run(self):
        exchange = None
        pending, published, sent, next_at = {}, {}, {}, {}
        next_camera = 0

        def collect_results():
            now = time.monotonic()
            health = read_json(self.runtime_dir / 'health.json') or {}
            healthy = (health.get('state') in ('running', 'inferencing', 'degraded') and
                       0 <= now - health.get('updated_monotonic', 0) < 8)
            status = ('推理后端在线' if healthy else '后端未运行，请先启动感知环境')
            if health.get('last_error') and healthy:
                status = '推理异常：' + str(health['last_error'])[:120]
            if not healthy:
                with self._lock:
                    self._outputs.clear()
            for camera in list(pending):
                if self._stop.is_set():
                    break
                request, image, key, distance_block_reason = pending[camera]
                with self._lock:
                    current = self._inputs.get(camera)
                # Expired work must not hold a camera's only submission slot
                # for the transport's five-second timeout.
                age = time.monotonic() - request['received_monotonic']
                if (current is None or current.generation != key[0] or
                        current.serial != request['serial'] or not 0 <= age <= self.max_age_s):
                    pending.pop(camera)
                    continue
                if not healthy:
                    continue
                with self._lock:
                    revision = self._min_settings_revision
                result = exchange.read_result(request, min_settings_revision=revision or None)
                if result is None:
                    continue
                pending.pop(camera)
                # File I/O can block; never use the iteration's old clock to
                # accept a result or report a delivery rate.
                received_at = time.monotonic()
                if result['error']:
                    status = '推理异常：' + result['error'][:120]
                    continue
                if not 0 <= received_at - result['received_monotonic'] <= self.max_age_s:
                    continue
                if distance_block_reason:
                    result = dict(result, distance_block_reason=distance_block_reason,
                        detections=[dict(d, distance_m=None, position_m=None, lidar_id=None,
                            distance_quality={'status': 'rejected', 'reason': distance_block_reason})
                            for d in result['detections']])
                with self._lock:
                    current = self._inputs.get(camera)
                    if (self._stop.is_set() or current is None or current.generation != key[0]
                            or current.serial != request['serial'] or
                            (self._min_settings_revision and
                             result.get('settings_revision', -1) < self._min_settings_revision)):
                        continue
                    rate = self._rates.setdefault(camera, _ResultRate())
                    fps = rate.record(request['request_id'], received_at)
                    result['display_fps'] = fps
                    self._outputs[camera] = (result, image, key)
            return healthy, status

        try:
            # Exchange atomically creates private (0600) request, image and
            # result files. A root GUI can read a user's heartbeat but writes
            # requests that user's worker cannot read. Require matching UIDs
            # instead of advertising a healthy, unusable connection.
            if self.runtime_dir.exists():
                owner = self.runtime_dir.stat().st_uid
                if owner != os.geteuid():
                    raise PermissionError(
                        f'运行目录 UID={owner}，GUI UID={os.geteuid()}；'
                        '请使用与宿主推理进程相同的 UID/GID 启动 GUI')
            exchange = LatestFrameExchange(self.runtime_dir, max_age_s=5.0,
                                           frame_format=self.pipeline_profile['transport'])
            pause = .025
            while not self._stop.is_set():
                # A fresh GUI mailbox wakes an idle bridge without queuing frames.
                self._wake.wait(pause)
                self._wake.clear()
                if self._stop.is_set():
                    break
                self._refresh_inputs()
                healthy, status = collect_results()
                # Poll completed work promptly; idle/offline polling stays cheap.
                pause = .005 if healthy and pending else .025
                if healthy and len(pending) < self.pipeline_profile['max_inflight']:
                    for offset in range(len(CAMERAS)):
                        index = (next_camera + offset) % len(CAMERAS)
                        camera = CAMERAS[index]
                        self._refresh_inputs(camera)
                        with self._lock:
                            snapshot = self._inputs.get(camera)
                        now = time.monotonic()
                        if (self._stop.is_set() or snapshot is None or camera in pending or
                                (snapshot.serial, snapshot.key) == sent.get(camera) or now < next_at.get(camera, 0) or
                                not 0 <= now - snapshot.received_monotonic <= min(.5, self.max_age_s)):
                            continue
                        distance_block_reason = _distance_block_reason(snapshot)
                        request = exchange.publish(snapshot.image, camera=camera, serial=snapshot.serial,
                            generation=f'{self._epoch}:{snapshot.generation}',
                            # MVS counters may restart/wrap within an open stream.
                            # V1 frame_id is opaque, not a monotonic tracker index;
                            # retain the raw counter while tracking by receive time.
                            frame_id=f'mvs:{snapshot.frame_number}',
                            received_monotonic=snapshot.received_monotonic,
                            captured_at=snapshot.host_unix_ns / 1e9)
                        published[camera] = request
                        pending[camera] = (request, snapshot.image, snapshot.key, distance_block_reason)
                        sent[camera] = (snapshot.serial, snapshot.key)
                        next_at[camera] = now + self.interval_s
                        next_camera = (index + 1) % len(CAMERAS)
                        # One potentially expensive encode per turn. Drain
                        # results immediately, then select a fresh snapshot for
                        # the next camera without a mandatory 25-ms delay.
                        healthy, status = collect_results()
                        pause = 0.
                        break
                if healthy:
                    now = time.monotonic()
                    with self._lock:
                        rates = [self._rates[c].fps(now) if c in self._rates else 0.
                                 for c in self._inputs]
                    if rates:
                        status += (f' · {len(rates)}/10路 · 结果 {sum(rates):.1f} FPS'
                                   f' · 均值 {sum(rates)/len(rates):.1f} FPS（近3秒）')
                with self._lock:
                    self._status = status
        except Exception as exc:
            with self._lock:
                self._status = f'感知通信异常：{exc}'
                self._outputs.clear()
        finally:
            # Stop publishing; the external inference service remains available
            # for offline tools. Remove only requests created by this bridge.
            # Completed requests still own exchange files. Cleaning only the
            # pending map leaves a timestamp watermark that rejects re-enabling
            # detection on the same still-current camera snapshot.
            for camera, request in published.items():
                try:
                    with exchange.locked(camera):
                        current = exchange.peek(camera)
                        if current == request:
                            exchange.request_path(camera).unlink(missing_ok=True)
                            exchange.result_path(camera).unlink(missing_ok=True)
                            (exchange.root / request['image_path']).unlink(missing_ok=True)
                except OSError:
                    pass
            if exchange is not None:
                close = getattr(exchange, 'close', None)
                if callable(close):
                    close()


def settings_dialog(parent, runtime_dir, max_age_s, interval_s):
    dialog = QDialog(parent)
    dialog.setWindowTitle('目标检测设置')
    dialog.resize(560, 250)
    layout = QVBoxLayout(dialog)
    tip = QLabel('推理运行于独立环境；模型与标定来源由感知启动配置管理。')
    tip.setWordWrap(True)
    layout.addWidget(tip)
    form = QFormLayout()
    runtime = QLineEdit(str(runtime_dir))
    runtime.setToolTip('GUI与独立推理进程共同访问的交换目录')
    age = QDoubleSpinBox(); age.setRange(.1, 2); age.setValue(max_age_s); age.setSuffix(' 秒')
    rate = QDoubleSpinBox(); rate.setRange(0, 60)
    rate.setSpecialValueText('自动（完成后提交最新帧）')
    rate.setValue(1 / interval_s if interval_s > 0 else 0); rate.setSuffix(' FPS/路')
    form.addRow('运行目录', runtime)
    form.addRow('结果有效期', age)
    form.addRow('提交频率上限', rate)
    layout.addLayout(form)
    note = QLabel('每路最多一个待处理请求，十路公平轮转。FPS为近3秒不同有效结果数/3；实际频率取决于算力。过期结果自动隐藏；距离指相机光心到目标可见表面代表位置。')
    note.setWordWrap(True); layout.addWidget(note)
    buttons = QDialogButtonBox(QDialogButtonBox.Ok | QDialogButtonBox.Cancel)
    buttons.accepted.connect(dialog.accept); buttons.rejected.connect(dialog.reject)
    layout.addWidget(buttons)
    if dialog.exec_() == QDialog.Accepted:
        return Path(runtime.text()).expanduser(), age.value(), 1 / rate.value() if rate.value() else 0.
    return None
