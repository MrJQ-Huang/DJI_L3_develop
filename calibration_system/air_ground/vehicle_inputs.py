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

from .object_fusion import Observation, categories_compatible, rescue_weak_lidar_with_2d, transformed_box, vehicle_merge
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
    weak_observations: tuple = ()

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
        self.cloud_enabled = True
        self.lidar_conf = .25
        self.vision_conf = .25
        self.allowed_categories = frozenset(('person', 'vehicle', 'cyclist'))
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

    def lidar_detections_with_weak(self, now):
        available = []
        observations = []
        weak_observations = []
        weak_floor = min(self.lidar_conf, max(.18, self.lidar_conf * .55))
        frame = self.xsim_slot.read() if self.xsim_slot is not None else None
        if frame is not None:
            row = frame.record
        elif self.prediction_path is not None:
            row = self._json(self.prediction_path, self.prediction_path.suffix == '.jsonl')
        else:
            row = self._json(self.runtime / 'xsim_live.json')
            if row.get('state') == 'stopped':
                row = {}
        stamp = row.get('source', {}).get('received_monotonic')
        if isinstance(stamp, (int, float)) and -.05 <= now - stamp <= .65:
            lidar_from_model = inverse(rigid_transform(row.get('model_from_input')))
            available.append('XSIM')
            candidates = []
            for index, (box, score, label) in enumerate(zip(row.get('pred_boxes', []), row.get('pred_scores', []),
                                                            row.get('pred_labels', []))):
                category = PILLAR_CLASSES.get(label)
                if (category in self.allowed_categories and len(box) == 7
                        and np.isfinite(box).all() and min(box[3:6]) > 0 and score >= weak_floor):
                    candidates.append((float(score), index, category, transformed_box(box, lidar_from_model)))
            candidates.sort(key=lambda item: item[0], reverse=True)
            for score, index, category, world_box in candidates:
                min_sep = 1.6 if category == 'vehicle' else .65
                pool = (*observations, *weak_observations)
                if any(categories_compatible(existing.category, category,
                                             float(np.linalg.norm(np.subtract(existing.box[:2], world_box[:2]))))
                       and np.linalg.norm(np.subtract(existing.box[:2], world_box[:2])) < min_sep
                       for existing in pool):
                    continue
                obs = Observation(world_box, category, score, stamp,
                                  'lidar', .15, source_id=f'xsim{index}')
                if score >= self.lidar_conf:
                    observations.append(obs)
                else:
                    weak_observations.append(obs)
        row = self._json(self.bev_path)
        stamp = row.get('capture_timestamp')
        if (row.get('state') == 'ready' and row.get('capture_clock_domain') == 'host_monotonic'
                and isinstance(stamp, (int, float)) and -.05 <= now - stamp <= .65):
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
                    if (category in self.allowed_categories and len(box) >= 7
                            and np.isfinite(box[:7]).all() and min(box[3:6]) > 0 and score >= weak_floor):
                        value = Observation(transformed_box(box, matrix), category,
                                            float(score), stamp, 'lidar', .25, source_id=f'bev{index}')
                        target_list = observations if score >= self.lidar_conf else weak_observations
                        if all(item.category != category or np.linalg.norm(np.subtract(item.box[:2], value.box[:2])) > .8
                               for item in (*observations, *weak_observations)):
                            target_list.append(value)
        return observations, weak_observations, available

    def lidar_detections(self, now):
        observations, _weak, available = self.lidar_detections_with_weak(now)
        return observations, available

    def _vision(self, camera, result, session):
        if session is None or session.measurement_errors(camera, 'AT128'):
            return [], []
        lidar_from_camera = inverse(session.transform(camera, 'AT128'))
        values = []
        unranged = []
        stamp = result['received_monotonic']
        unranged_floor = max(.35, self.vision_conf)
        for item in result.get('detections', ()):
            category = class_name(item.get('class_name', item.get('label')))
            if category not in self.allowed_categories:
                continue
            score = float(item.get('confidence', item.get('score', 0.)))
            bbox = item.get('bbox_xyxy')
            position = item.get('position_m')
            has_3d = position is not None and np.isfinite(position).all() and item.get('lidar_id') == 'AT128'
            if has_3d and score >= self.vision_conf:
                size = SIZES[category]
                # The distance estimate is a surface cluster, with a larger position variance.
                center = lidar_from_camera[:3, :3] @ position + lidar_from_camera[:3, 3]
                values.append(Observation((*center.tolist(), *size, 0.), category,
                                          score, stamp, 'cam+range', .35,
                                          camera, tuple(bbox), item.get('track_id')))
            elif not has_3d and score >= unranged_floor and bbox is not None and len(bbox) >= 4 and np.isfinite(bbox[:4]).all():
                unranged.append((camera, category, score, tuple(bbox[:4]), stamp, item.get('track_id')))
        return values, unranged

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
        if self.cloud_enabled:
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
        vision, unranged_2d, detection_rows = [], [], ()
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
                    ranged, unranged = self._vision(camera, result, session)
                    vision.extend(ranged)
                    unranged_2d.extend(unranged)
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
        lidar, weak_lidar, extras = self.lidar_detections_with_weak(now)
        rescued, rem_weak = rescue_weak_lidar_with_2d(weak_lidar, unranged_2d, session)
        merged = vehicle_merge(vision, [*lidar, *rescued])
        if rem_weak and merged:
            rem_weak = tuple(
                w for w in rem_weak
                if all(
                    not categories_compatible(m.category, w.category, float(np.linalg.norm(np.subtract(m.box[:2], w.box[:2]))))
                    or np.linalg.norm(np.subtract(m.box[:2], w.box[:2])) >= .65
                    for m in merged
                )
            )
        return VehicleSample(stamp, points, secondary, merged, self.camera,
                             image, image_stamp, transform, k, coeff, detection_rows,
                             tuple(available + extras), ' · '.join(messages), size, serial, image_serial,
                             rem_weak)
