"""Read the existing vehicle cloud history and perception exchanges."""

from dataclasses import dataclass
import json
from pathlib import Path
import time

import numpy as np

from calibration_system.perception.calibration.session import CalibrationError, load_session
from calibration_system.perception.fusion.history import CloudHistoryError, load_nearest_cloud
from calibration_system.perception.runtime.exchange import LatestFrameExchange
from calibration_system.xsim_pointpillars.inputs import rigid_transform

from .object_fusion import Observation, transformed_box, vehicle_merge
from .registration import inverse, transform_points


PILLAR_CLASSES = {1: 'vehicle', 2: 'person', 3: 'cyclist'}
SIZES = {'vehicle': (3.6, 1.65, 1.5), 'person': (.65, .65, 1.7), 'cyclist': (1.75, .72, 1.55)}
CAMERAS = tuple(f'cam{i}' for i in range(1, 11))


@dataclass(frozen=True)
class VehicleSample:
    stamp: float | None = None
    points: np.ndarray | None = None
    secondary: np.ndarray | None = None
    observations: tuple = ()
    camera: str = 'cam1'
    image: np.ndarray | None = None
    image_stamp: float | None = None
    optical_from_lidar: np.ndarray | None = None
    k: tuple = ()
    distortion: tuple = ()
    detections: tuple = ()
    available: tuple = ()
    diagnostic: str = ''
    camera_size: tuple = ()
    camera_serial: str | None = None
    image_serial: str | None = None

    @property
    def projection_size(self):
        if self.optical_from_lidar is None or not self.k:
            return ()
        if self.camera_size:
            return tuple(self.camera_size)
        # Earlier recordings stored the calibrated image but no separate dimensions.
        return self.image.shape[1::-1] if self.image is not None else ()


def class_name(value):
    name = str(value).lower()
    if name in ('person', 'pedestrian'):
        return 'person'
    if name in ('car', 'truck', 'bus', 'vehicle', 'van'):
        return 'vehicle'
    if name in ('bicycle', 'cyclist', 'motorcycle', 'motorcyclist'):
        return 'cyclist'
    return None


def cloud_array(cloud):
    strength = cloud.intensity
    if strength is None:
        strength = np.zeros(len(cloud.xyz), np.float32)
    result = np.column_stack((cloud.xyz, strength)).astype(np.float32)
    result.setflags(write=False)
    return result


class VehicleObservationCollector:
    def __init__(self, runtime, session_path=None, xsim_slot=None, prediction_path=None,
                 bev_path=None, qt_from_lidar=None):
        self.runtime = Path(runtime)
        self.exchange = None
        self.session_path = Path(session_path) if session_path else None
        self.session = None
        self.last_check = -float('inf')
        self.xsim_slot = xsim_slot
        self.prediction_path = Path(prediction_path) if prediction_path else None
        self.bev_path = Path(bev_path) if bev_path else None
        self.qt_from_lidar = rigid_transform(qt_from_lidar) if qt_from_lidar is not None else None
        self.camera = 'cam1'
        self._session_qt = None

    def calibration(self, now):
        if self.session_path is not None and now - self.last_check >= .6:
            self.last_check = now
            try:
                if self.session is None or not self.session.is_current():
                    self.session = load_session(self.session_path)
                    self._session_qt = self._qt_transform(self.session)
            except (CalibrationError, OSError, ValueError, KeyError):
                self.session = None
                self._session_qt = None
        return self.session

    @staticmethod
    def _qt_transform(session):
        for camera in CAMERAS:
            if not session.measurement_errors(camera, 'AT128') and not session.measurement_errors(camera, 'QT128'):
                return inverse(session.transform(camera, 'AT128')) @ session.transform(camera, 'QT128')
        return None

    @staticmethod
    def _json(path, tail=False):
        if path is None or not path.is_file():
            return {}
        try:
            with path.open('rb') as file:
                if tail:
                    file.seek(max(0, path.stat().st_size - 2_000_000))
                    content = file.read(2_000_000).splitlines()
                    return json.loads(content[-1]) if content else {}
                content = file.read(2_000_001)
            return json.loads(content) if len(content) <= 2_000_000 else {}
        except (OSError, ValueError, IndexError):
            return {}

    def lidar_detections(self, now):
        available = []
        observations = []
        frame = self.xsim_slot.read() if self.xsim_slot is not None else None
        row = frame.record if frame is not None else self._json(
            self.prediction_path, self.prediction_path is not None and self.prediction_path.suffix == '.jsonl')
        stamp = row.get('source', {}).get('received_monotonic')
        if isinstance(stamp, (int, float)) and -.02 <= now - stamp <= .5:
            lidar_from_model = inverse(rigid_transform(row.get('model_from_input')))
            available.append('XSIM')
            for index, (box, score, label) in enumerate(zip(row.get('pred_boxes', []), row.get('pred_scores', []),
                                                           row.get('pred_labels', []))):
                if label in PILLAR_CLASSES and len(box) == 7 and np.isfinite(box).all() and min(box[3:6]) > 0 and score >= .25:
                    observations.append(Observation(transformed_box(box, lidar_from_model), PILLAR_CLASSES[label],
                                                    float(score), stamp, 'lidar', .15, source_id=f'xsim{index}'))
        row = self._json(self.bev_path)
        stamp = row.get('capture_timestamp')
        if (row.get('state') == 'ready' and row.get('capture_clock_domain') == 'host_monotonic'
                and isinstance(stamp, (int, float)) and -.02 <= now - stamp <= .5):
            # A model-reference output needs its explicit inverse calibration in metres.
            matrix = row.get('T_at128_from_model')
            if matrix is None and row.get('coordinate_frame') in ('AT128', 'at128_lidar'):
                matrix = np.eye(4)
            if matrix is not None:
                available.append('BEV')
                matrix = rigid_transform(matrix)
                classes = tuple(row.get('classes', ()))
                for index, (box, score, label) in enumerate(zip(row.get('boxes', []), row.get('scores', []),
                                                               row.get('labels', []))):
                    category = class_name(classes[label]) if isinstance(label, int) and 0 <= label < len(classes) else class_name(label)
                    if category and len(box) >= 7 and np.isfinite(box[:7]).all() and min(box[3:6]) > 0 and score >= .25:
                        value = Observation(transformed_box(box, matrix), category,
                                            float(score), stamp, 'lidar', .25, source_id=f'bev{index}')
                        if all(item.category != category or np.linalg.norm(np.subtract(item.box[:2], value.box[:2])) > .8
                               for item in observations):
                            observations.append(value)
        return observations, available

    def _vision(self, camera, result, session):
        if session is None or session.measurement_errors(camera, 'AT128'):
            return []
        lidar_from_camera = inverse(session.transform(camera, 'AT128'))
        values = []
        for item in result.get('detections', ()):
            category = class_name(item.get('class_name', item.get('label')))
            position = item.get('position_m')
            if category is None or position is None or not np.isfinite(position).all() or item.get('lidar_id') != 'AT128':
                continue
            size = SIZES[category]
            # The distance estimate is a surface cluster, with a larger position variance.
            center = lidar_from_camera[:3, :3] @ position + lidar_from_camera[:3, 3]
            values.append(Observation((*center.tolist(), *size, 0.), category,
                                      float(item.get('confidence', item.get('score', 0.))),
                                      result['received_monotonic'], 'cam+range', .35,
                                      camera, tuple(item['bbox_xyxy']), item.get('track_id')))
        return values

    @staticmethod
    def _matches_profile(cloud, model, session):
        if cloud is None:
            return False
        profile = session.lidars.get(model, {}) if session is not None else {}
        return (cloud.frame_id == profile.get('frame', f'{model.lower()}_lidar')
                and cloud.serial == profile.get('serial', cloud.serial))

    def poll(self, now=None):
        now = time.monotonic() if now is None else now
        session = self.calibration(now)
        points = secondary = None
        stamp = None
        messages, available = [], []
        try:
            cloud = load_nearest_cloud(self.runtime / 'clouds', 'AT128', timestamp=now, max_time_delta_s=.5, now=now)
            if self._matches_profile(cloud, 'AT128', session):
                points, stamp = cloud_array(cloud), cloud.timestamp
                available.append('AT128')
            qt_transform = self.qt_from_lidar if self.qt_from_lidar is not None else self._session_qt
            if qt_transform is not None:
                qt = load_nearest_cloud(self.runtime / 'clouds', 'QT128', timestamp=stamp or now, now=now)
                if self._matches_profile(qt, 'QT128', session):
                    secondary = transform_points(qt_transform, cloud_array(qt))
                    secondary.setflags(write=False)
                    available.append('QT128')
        except (CloudHistoryError, ValueError) as error:
            messages.append(str(error))
        vision, detection_rows = [], ()
        image = image_stamp = image_serial = None
        transform, k, coeff = None, (), ()
        size, serial = (), None
        if session is not None and not session.measurement_errors(self.camera, 'AT128'):
            record = session.cameras[self.camera]
            transform = session.transform(self.camera, 'AT128')
            transform.setflags(write=False)
            k, coeff = tuple(record.K.ravel()), tuple(record.D.ravel())
            size, serial = (record.width, record.height), record.serial
        if self.exchange is None and (self.runtime / 'requests').is_dir():
            self.exchange = LatestFrameExchange(self.runtime)
        for camera in CAMERAS if self.exchange else ():
            try:
                request = self.exchange.peek(camera)
                if not request or not -.02 <= now - request.get('received_monotonic', -10) <= .5:
                    continue
                result = self.exchange.read_result(request, now=now)
                if result is not None:
                    vision.extend(self._vision(camera, result, session))
                    if 'YOLO' not in available:
                        available.append('YOLO')
                if camera == self.camera:
                    packet = self.exchange.snapshot(camera, request, now=now)
                    if packet is not None:
                        _, image = packet
                        image.setflags(write=False)
                        image_stamp = request['received_monotonic']
                        image_serial = request['serial']
                        detection_rows = tuple((tuple(d['bbox_xyxy']), d.get('class_name', d.get('label', '')),
                                                d.get('distance_m'), d.get('confidence', d.get('score')))
                                               for d in (result or {}).get('detections', ()))
            except (OSError, ValueError, KeyError, TypeError):
                continue
        lidar, extras = self.lidar_detections(now)
        return VehicleSample(stamp, points, secondary, vehicle_merge(vision, lidar), self.camera,
                             image, image_stamp, transform, k, coeff, detection_rows,
                             tuple(available + extras), ' · '.join(messages), size, serial, image_serial)
