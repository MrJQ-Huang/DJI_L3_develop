"""Time-gated multimodal fusion and tracking in the stationary vehicle frame."""

from dataclasses import dataclass, replace
import math

import numpy as np
from scipy.optimize import linear_sum_assignment
from scipy.spatial.transform import Rotation

from .registration import inverse, rigid, yaw_transform


VEHICLE_ONLY = 'VEHICLE_ONLY'
CO_OBSERVED = 'CO_OBSERVED'
UAV_BLIND_SPOT = 'UAV_BLIND_SPOT'
COLORS = {VEHICLE_ONLY: '#4da3ff', CO_OBSERVED: '#3ad97a', UAV_BLIND_SPOT: '#ff922b'}
LABELS = {VEHICLE_ONLY: '车端自见', CO_OBSERVED: '空地共视', UAV_BLIND_SPOT: 'UAV 补盲'}
BOX_SIGNS = np.array([(x, y, z) for z in (-.5, .5) for y in (-.5, .5) for x in (-.5, .5)])
BOX_EDGES = tuple((i, i ^ bit) for i in range(8) for bit in (1, 2, 4) if i < i ^ bit)


@dataclass(frozen=True)
class Observation:
    box: tuple
    category: str
    confidence: float
    stamp: float
    modality: str
    std_m: float
    camera: str | None = None
    bbox: tuple | None = None
    source_id: str | int | None = None


@dataclass(frozen=True)
class GlobalTarget:
    identity: int
    box: tuple
    category: str
    confidence: float
    role: str
    velocity_xy: tuple
    vehicle: Observation | None
    uav: Observation | None
    predicted: bool

    @property
    def distance_m(self):
        return math.hypot(*self.box[:2])

    @property
    def bearing_deg(self):
        return math.degrees(math.atan2(self.box[1], self.box[0]))

    @property
    def speed_mps(self):
        return math.hypot(*self.velocity_xy)


def transformed_box(box, matrix):
    center = matrix[:3, :3] @ box[:3] + matrix[:3, 3]
    direction = matrix[:3, :3] @ (math.cos(box[6]), math.sin(box[6]), 0)
    return (*center.tolist(), *box[3:6], math.atan2(direction[1], direction[0]))


def corners(box):
    rotation = yaw_transform(yaw_deg=math.degrees(box[6]))[:3, :3]
    return (BOX_SIGNS * box[3:6]) @ rotation.T + box[:3]


def assignments(cost):
    if not cost.size:
        return []
    rows, columns = linear_sum_assignment(cost)
    return [(int(a), int(b)) for a, b in zip(rows, columns) if cost[a, b] < 1000.]


def observation_pairs(first, second, gate, max_skew=.35):
    cost = np.full((len(first), len(second)), 1000.)
    for a, lhs in enumerate(first):
        for b, rhs in enumerate(second):
            if lhs.category != rhs.category or abs(lhs.stamp - rhs.stamp) > max_skew:
                continue
            distance = math.dist(lhs.box[:2], rhs.box[:2])
            if distance <= gate(lhs.category) and abs(lhs.box[2] - rhs.box[2]) < 1.15:
                cost[a, b] = distance + .3 * abs(lhs.stamp - rhs.stamp)
    return assignments(cost)


def vehicle_merge(vision, lidar):
    matches = observation_pairs(vision, lidar, lambda _: .9)
    consumed_cam = {a for a, _ in matches}
    consumed_lidar = {b for _, b in matches}
    coupled = [replace(lidar[b], confidence=1 - (1 - vision[a].confidence) * (1 - lidar[b].confidence),
                       camera=vision[a].camera, bbox=vision[a].bbox, modality='cam+lidar')
               for a, b in matches]
    unpaired = sorted((item for i, item in enumerate(vision) if i not in consumed_cam),
                      key=lambda item: (item.stamp, item.confidence), reverse=True)
    result = [*coupled, *(item for i, item in enumerate(lidar) if i not in consumed_lidar)]
    for item in unpaired:
        if not any(other.category == item.category and abs(other.stamp - item.stamp) < .3
                   and math.dist(other.box[:3], item.box[:3]) < .55 for other in result):
            result.append(item)
    return tuple(result)


def project_box(box, optical_from_world, camera_matrix, distortion, dimensions):
    import cv2

    xyz = corners(box) @ optical_from_world[:3, :3].T + optical_from_world[:3, 3]
    if np.any(xyz[:, 2] <= .50) or not np.isfinite(xyz).all():
        return None
    values = cv2.projectPoints(xyz, np.zeros(3), np.zeros(3),
                               np.asarray(camera_matrix, dtype=float).reshape(3, 3),
                               np.asarray(distortion, dtype=float) if len(distortion) else None)[0][:, 0]
    if not np.isfinite(values).all():
        return None
    low, high = values.min(axis=0), values.max(axis=0)
    low = np.maximum(low, 0)
    high = np.minimum(high, np.asarray(dimensions) - 1)
    if np.any(high <= low):
        return None
    return tuple(map(tuple, values.tolist())), tuple(np.r_[low, high].tolist())


def project_blindspot_to_camera(target, optical_from_world, k, distortion, dimensions):
    if target.role not in (UAV_BLIND_SPOT, CO_OBSERVED):
        return None
    return project_box(target.box, optical_from_world, k, distortion, dimensions)


def overlap(a, b):
    shared = np.maximum(np.minimum(a[2:4], b[2:4]) - np.maximum(a[:2], b[:2]), 0.).prod()
    size = np.maximum(a[2:4] - a[:2], 0.).prod() + np.maximum(b[2:4] - b[:2], 0.).prod()
    return float(shared / max(size - shared, 1e-9))


def uav_optical_from_ground(metadata):
    pose = metadata.get('pose')
    extrinsics = metadata.get('extrinsics')
    if not pose or not extrinsics:
        return None
    axes = np.array([[0, -1, 0], [0, 0, -1], [1, 0, 0]])
    optical = rigid(axes @ Rotation.from_euler('xyz', extrinsics['rotation_deg'],
                                               degrees=True).as_matrix(),
                    extrinsics['translation_m'])
    return optical @ inverse(rigid(pose['level_from_lidar'], (0., 0., pose['uav_height_m'])))


def project_uav_tracks(snapshot):
    cloud, rgb, camera = snapshot.cloud, snapshot.rgb, snapshot.camera
    if not (cloud and rgb and camera) or abs(cloud.capture_monotonic - rgb.capture_monotonic) > .25:
        return ()
    optical = uav_optical_from_ground(cloud.metadata)
    if optical is None:
        return ()
    calibration = camera.value
    result = []
    for track in cloud.metadata.get('tracks_3d', ()):
        box = track.get('box', ())
        if len(box) >= 7:
            shape = project_box(box, optical, calibration.k, calibration.d,
                                (calibration.width, calibration.height))
            if shape is not None:
                result.append((track['id'], shape))
    return tuple(result)


def uav_observations(frame, world_from_ground, rgb=None, camera=None):
    detections = frame.metadata.get('tracks_3d', ())
    observations = []
    mapped_boxes = {}
    if (rgb is not None and camera is not None and detections
            and abs(rgb.capture_monotonic - frame.capture_monotonic) < .25):
        optical = uav_optical_from_ground(frame.metadata)
        if optical is not None:
            rgb_boxes = rgb.metadata.get('boxes_2d', ())
            costs = np.full((len(detections), len(rgb_boxes)), 1000.)
            calibration = camera.value
            for row, track in enumerate(detections):
                out = project_box(track['box'], optical, calibration.k, calibration.d,
                                  (calibration.width, calibration.height))
                if out is None:
                    continue
                for col, box in enumerate(rgb_boxes):
                    agreement = overlap(np.asarray(out[1]), np.asarray(box[:4]))
                    if agreement >= .18:
                        costs[row, col] = 1. - agreement
            mapped_boxes = {row: tuple(rgb_boxes[col][:4]) for row, col in assignments(costs)}
    for index, track in enumerate(detections):
        box = tuple(track['box'][:7])
        if len(box) != 7 or not np.isfinite(box).all() or min(box[3:6]) <= 0:
            continue
        delta = track.get('observation_stamp_s', frame.source_stamp_ns * 1e-9) - frame.source_stamp_ns * 1e-9
        if not -.65 <= delta <= .05:
            continue
        source = track.get('source', 'lidar')
        observations.append(Observation(transformed_box(box, world_from_ground), 'person',
                                        float(track['score']), frame.capture_monotonic + delta, source,
                                        .42 if source == 'frustum' else .20,
                                        'uav' if index in mapped_boxes else None, mapped_boxes.get(index), track['id']))
    return tuple(observations)


class _Track:
    def __init__(self, identity, box, category, stamp):
        self.id = identity
        self.state = np.array([*box[:3], 0., 0.])
        self.covariance = np.diag([.10, .10, .13, 1., 1.])
        self.oriented = np.array(box[3:7])
        self.category = category
        self.last_time = stamp
        self.last_measure = stamp
        self.signature = None
        self.vehicle = self.uav = None
        self.score = 0.

    def predict(self, now):
        dt = min(max(now - self.last_time, 0.), .35)
        dynamics = np.eye(5)
        dynamics[0, 3] = dynamics[1, 4] = dt
        self.state = dynamics @ self.state
        self.covariance = dynamics @ self.covariance @ dynamics.T + np.diag([.06, .06, .05, .4, .4]) * dt
        self.last_time = now

    def update(self, group, now):
        vehicle, uav, box, uncertainty, confidence = group
        signature = tuple((obs.source_id, obs.stamp, obs.modality) for obs in (vehicle, uav) if obs)
        if signature != self.signature:
            covariance = np.eye(3) * uncertainty ** 2
            gain = np.linalg.solve(self.covariance[:3, :3] + covariance, self.covariance[:3, :]).T
            self.state += gain @ (np.array(box[:3]) - self.state[:3])
            self.covariance -= gain @ self.covariance[:3, :]
            self.oriented[:3] = .60 * self.oriented[:3] + .40 * np.array(box[3:6])
            offset = (box[6] - self.oriented[3] + math.pi / 2) % math.pi - math.pi / 2
            self.oriented[3] += .4 * offset
            self.score = confidence
            self.signature = signature
        self.last_measure = max(obs.stamp for obs in (vehicle, uav) if obs)
        self.vehicle, self.uav = vehicle, uav

    def result(self, now):
        role = CO_OBSERVED if self.vehicle and self.uav else VEHICLE_ONLY if self.vehicle else UAV_BLIND_SPOT
        return GlobalTarget(self.id, (*self.state[:3].tolist(), *self.oriented.tolist()), self.category,
                            self.score, role, tuple(self.state[3:].tolist()),
                            self.vehicle, self.uav, now - self.last_measure > .35)


class GlobalAirGroundObjectFuser:
    def __init__(self):
        self.tracks = []
        self.next_id = 1

    @staticmethod
    def gate(category):
        return 1.2 if category == 'person' else 2.2

    @staticmethod
    def group(vehicle, uav):
        if not vehicle or not uav:
            item = vehicle or uav
            return vehicle, uav, item.box, item.std_m, item.confidence
        weights = np.reciprocal(np.square([vehicle.std_m, uav.std_m]))
        xyz = np.average([vehicle.box[:3], uav.box[:3]], weights=weights, axis=0)
        anchor = vehicle if 'lidar' in vehicle.modality else uav
        return (vehicle, uav, (*xyz, *anchor.box[3:]), float(np.sqrt(1 / weights.sum())),
                1 - (1 - vehicle.confidence) * (1 - uav.confidence))

    def update(self, vehicle, uav, now):
        vehicle = [item for item in vehicle if -.05 <= now - item.stamp <= .5]
        uav = [item for item in uav if -.05 <= now - item.stamp <= .5]
        paired = observation_pairs(vehicle, uav, self.gate)
        veh_rows, uav_rows = {a for a, _ in paired}, {b for _, b in paired}
        groups = [self.group(vehicle[a], uav[b]) for a, b in paired]
        groups += [self.group(item, None) for i, item in enumerate(vehicle) if i not in veh_rows]
        groups += [self.group(None, item) for i, item in enumerate(uav) if i not in uav_rows]
        self.tracks = [track for track in self.tracks if now - track.last_measure < .7]
        for track in self.tracks:
            track.predict(now)
        cost = np.full((len(self.tracks), len(groups)), 1000.)
        for row, track in enumerate(self.tracks):
            for col, (vehicle_observation, uav_observation, box, _, _) in enumerate(groups):
                category = (vehicle_observation or uav_observation).category
                distance = math.dist(track.state[:2], box[:2])
                if category == track.category and distance <= self.gate(category):
                    cost[row, col] = distance + .25 * abs(track.state[2] - box[2])
        results = assignments(cost)
        for row, col in results:
            self.tracks[row].update(groups[col], now)
        claimed = {col for _, col in results}
        for index, group in enumerate(groups):
            if index in claimed:
                continue
            item = group[0] or group[1]
            track = _Track(self.next_id, group[2], item.category, now)
            track.update(group, now)
            self.tracks.append(track)
            self.next_id += 1
        return tuple(track.result(now) for track in self.tracks)

    def invalidate_uav(self):
        self.tracks = [track for track in self.tracks if track.vehicle]
        for track in self.tracks:
            track.uav = None
