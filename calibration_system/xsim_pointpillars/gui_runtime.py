"""One inference owner and bounded presentation exchange for the native GUI."""
from dataclasses import dataclass
from datetime import datetime
import gc
import json
from pathlib import Path
from threading import Event, Lock
import time
from zoneinfo import ZoneInfo

import numpy as np
from PyQt5.QtCore import QThread, pyqtSignal

from .inputs import (DETECTION_XY, boxes_to_input, decode_wire, prepare_detection,
                     restrict_predictions, rigid_transform)

ROOT = Path(__file__).resolve().parents[2]
BASE = ROOT / 'data/xsim_pointpillars'


def timestamp():
    return datetime.now(ZoneInfo('Asia/Shanghai')).strftime('%Y%m%d_%H%M%S_%f')


def default_precision():
    try:
        report = json.loads((BASE/'acceleration_validation.json').read_text())
        selected = report['selected_precision']
        if selected in ('tf32', 'fp16') and report['candidates'][selected]['accepted']:
            return selected
    except (OSError, ValueError, KeyError, TypeError):
        pass
    return 'fp32'


def write_json(path, value):
    Path(path).write_text(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False) + '\n')


def driver_port_in_use():
    """Read-only check on this host-network ROS deployment; never bind or steal UDP."""
    for name in ('udp', 'udp6'):
        for line in Path('/proc/net', name).read_text().splitlines()[1:]:
            if int(line.split()[1].rsplit(':', 1)[1], 16) == 2369:
                return True
    return False


class LatestSlot:
    """Readers receive one immutable snapshot; producers replace instead of queueing."""
    def __init__(self):
        self._lock = Lock()
        self._value = None

    def put(self, frame):
        with self._lock:
            self._value = frame

    def read(self):
        with self._lock:
            return self._value


@dataclass(frozen=True)
class Frame:
    sequence: int
    raw: np.ndarray
    transformed: np.ndarray
    model: np.ndarray
    prediction: dict
    payload: bytes
    record: dict
    completed_monotonic: float
    display: np.ndarray | None = None
    native_prediction: dict | None = None


def visible_indices(prediction, threshold, classes):
    """Presentation filtering only. Never edit the engine's arrays."""
    indices = np.flatnonzero((prediction['pred_scores'] >= threshold)
                            & np.isin(prediction['pred_labels'], list(classes)))
    return indices[np.argsort(-prediction['pred_scores'][indices], kind='stable')]


class InferenceWorker(QThread):
    status = pyqtSignal(str)
    failed = pyqtSignal(str)

    def __init__(self, output, start_driver=True, container='agps', transform=None,
                 record_predictions=True, engine_factory=None, source_factory=None, precision='fp32'):
        super().__init__()
        self.output = Path(output)
        self.start_driver = start_driver
        self.container = container
        self.transform = rigid_transform(transform)
        self.record_predictions = record_predictions
        self.precision = precision
        self.engine_factory = engine_factory
        self.source_factory = source_factory
        self.latest = LatestSlot()
        self.stop_event = Event()
        self.processed = 0
        self.source = None
        self.outcome = 'stopped'

    def request_stop(self):
        self.stop_event.set()

    def run(self):
        from .engine import Engine
        from .live import LiveSource
        engine = log = None
        failure = None
        started = time.monotonic()
        try:
            self.output.mkdir(parents=True, exist_ok=False)
            self.status.emit('正在核验源码、加载 '+self.precision.upper()+' 模型…')
            engine_args = (BASE/'runtime/L4DR', BASE/'models/pointpillar_20_4_4.yaml',
                           BASE/'models/job3999_epoch70.pth')
            engine = (self.engine_factory(*engine_args) if self.engine_factory else
                      Engine(*engine_args, precision=self.precision))
            write_json(self.output/'model_identity.json', engine.identity)
            write_json(self.output/'settings.json', dict(
                container=self.container, start_driver=self.start_driver,
                model_from_input=self.transform.tolist(), record_predictions=self.record_predictions,
                source_buffer_capacity=1, display_buffer_capacity=1,
                axes='X forward, Y left, Z up', unit='m',
                precision=self.precision, detection_xy_m=list(DETECTION_XY),
                detection_policy='crop model input and restrict output box centers; display FOV unchanged',
                installation='User reports 1.8m level; physical axis verification pending'))
            if self.stop_event.is_set():
                return
            if self.start_driver and driver_port_in_use():
                raise RuntimeError('UDP 2369 已被占用，请选择“订阅已有 AT128 采集”；未启动第二个驱动')
            self.source = (self.source_factory or LiveSource)(self.container, self.start_driver,
                                                            self.output/'ros-source.log')
            if self.record_predictions:
                log = (self.output/'predictions.jsonl').open('w', buffering=1)
            self.status.emit('等待完整 AT128 点云…')
            previous = 0
            waiting_since = time.monotonic()
            last_stale = False
            first_completion = None
            while not self.stop_event.is_set():
                try:
                    seq, meta, payload = self.source.read(after=previous, timeout=.25)
                except TimeoutError:
                    elapsed = time.monotonic() - waiting_since
                    if not self.processed and elapsed > 25:
                        raise RuntimeError('25 秒内未收到点云，请查看 ros-source.log 和驱动占用情况')
                    if self.processed and elapsed > 2 and not last_stale:
                        self.status.emit('点云已中断，正在等待恢复；画面为历史帧')
                        last_stale = True
                    continue
                if self.stop_event.is_set():
                    break
                begin = time.monotonic()
                # Source metadata belongs to this snapshot; never mutate the source reader's copy.
                meta = dict(meta, source_sequence=seq, skipped_since_previous=max(0, seq-previous-1))
                previous = seq
                raw = decode_wire(meta, payload)
                transformed, display, points, counts = prepare_detection(raw, self.transform)
                prepared = time.monotonic()
                native_pred, timing = engine.predict(points, f'frame{seq:08d}')
                pred = restrict_predictions(native_pred)
                done = time.monotonic()
                first_completion = done if first_completion is None else first_completion
                self.processed += 1
                timing = dict(timing, decode_transform_crop_ms=(prepared-begin)*1000,
                    receive_to_prediction_ms=(done-meta['received_monotonic'])*1000,
                    source_received=self.source.sequence,
                    source_skipped=max(0, seq-self.processed),
                    inference_hz=((self.processed-1)/(done-first_completion)
                                  if self.processed > 1 else None))
                span = (self.source.last_received_monotonic - self.source.first_received_monotonic
                        if self.source.sequence > 1 else 0)
                timing['source_hz'] = (self.source.sequence-1)/span if span > 0 else None
                record = dict(sequence=seq, source=meta, counts=counts, timings=timing,
                    model_from_input=self.transform.tolist(), unit='m', model_axes='X forward, Y left, Z up',
                    box_format='center_x,center_y,center_z,dx,dy,dz,yaw_rad',
                    model_identity=engine.identity,
                    detection_xy_m=list(DETECTION_XY),
                    native_prediction_count=len(native_pred['pred_boxes']),
                    removed_box_centers_outside_detection_xy=len(native_pred['pred_boxes'])-len(pred['pred_boxes']),
                    pred_boxes=pred['pred_boxes'].tolist(), pred_scores=pred['pred_scores'].tolist(),
                    pred_labels=pred['pred_labels'].tolist())
                if log:
                    log.write(json.dumps(record, ensure_ascii=False, allow_nan=False)+'\n')
                for array in (raw, transformed, display, points, *pred.values(), *native_pred.values()):
                    array.setflags(write=False)
                self.latest.put(Frame(seq, raw, transformed, points, pred, payload, record, done,
                                      display=display, native_prediction=native_pred))
                if self.processed == 1 or last_stale:
                    self.status.emit('实时推理中')
                last_stale = False
                waiting_since = time.monotonic()
        except Exception as exc:
            self.outcome = 'failed'
            failure = str(exc)
            self.failed.emit(failure)
        finally:
            if self.source is not None:
                self.status.emit('正在释放订阅及本程序启动的驱动…')
                try:
                    self.source.close()
                except Exception as exc:
                    failure = str(exc) if failure is None else failure+'; '+str(exc)
                    self.outcome = 'failed'
                    self.failed.emit(str(exc))
            if log:
                log.close()
            if self.output.is_dir():
                try:
                    write_json(self.output/'summary.json', dict(
                        status=self.outcome, error=failure, processed_frames=self.processed,
                        source_received=self.source.sequence if self.source else 0,
                        elapsed_s=time.monotonic()-started,
                        upstream_packet_loss_measured=False,
                        source_buffer_capacity=1, display_buffer_capacity=1))
                except OSError as exc:
                    self.outcome = 'failed'
                    self.failed.emit('保存运行汇总失败：'+str(exc))
            # The native timing wrapper owns a reference cycle with its model.
            if engine is not None:
                del engine
                gc.collect()
                import sys
                if 'torch' in sys.modules:
                    sys.modules['torch'].cuda.empty_cache()


def save_snapshot(folder, frame, display, image=None):
    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=False)
    # A marker distinguishes interrupted/partial snapshots from complete captures.
    write_json(folder/'snapshot.json', dict(status='writing', sequence=frame.sequence))
    np.save(folder/'raw_xyz.npy', frame.raw, allow_pickle=False)
    np.save(folder/'transformed_xyz.npy', frame.transformed, allow_pickle=False)
    np.save(folder/'model_xyz.npy', frame.model, allow_pickle=False)
    if frame.display is not None:
        np.save(folder/'display_xyz.npy', frame.display, allow_pickle=False)
    centers, quats = boxes_to_input(frame.prediction['pred_boxes'],
                                   np.array(frame.record['model_from_input']))
    np.savez(folder/'predictions.npz', **frame.prediction,
             input_centers=centers, input_orientation_xyzw=quats)
    if frame.native_prediction is not None:
        np.savez(folder/'native_predictions.npz', **frame.native_prediction)
    (folder/'pointcloud2.data').write_bytes(frame.payload)
    write_json(folder/'result.json', frame.record)
    write_json(folder/'display.json', display)
    if image is not None and not image.save(str(folder/'view.png')):
        raise OSError('Unable to save view.png')
    write_json(folder/'snapshot.json', dict(status='complete', sequence=frame.sequence))


class SnapshotWriter(QThread):
    saved = pyqtSignal(str)
    failed = pyqtSignal(str)

    def __init__(self, folder, frame, display, image):
        super().__init__()
        self.folder, self.frame, self.display, self.image = folder, frame, display, image

    def run(self):
        try:
            save_snapshot(self.folder, self.frame, self.display, self.image)
            self.saved.emit(str(self.folder))
        except Exception as exc:
            self.failed.emit(str(exc))
