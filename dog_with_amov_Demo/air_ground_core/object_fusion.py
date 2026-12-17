"""Time-gated multimodal fusion and tracking in the stationary vehicle frame."""

from __future__ import annotations

from dataclasses import dataclass, replace
import math

import numpy as np
from scipy.optimize import linear_sum_assignment
from scipy.spatial.transform import Rotation

from .registration import inverse, rigid, yaw_transform


VEHICLE_ONLY = 'VEHICLE_ONLY'
CO_OBSERVED = 'CO_OBSERVED'
UAV_BLIND_SPOT = 'UAV_BLIND_SPOT'
COLORS = {VEHICLE_ONLY: '#2ea8ff', CO_OBSERVED: '#2ee59d', UAV_BLIND_SPOT: '#ff922b'}
LABELS = {VEHICLE_ONLY: 'DOG 狗端识别', CO_OBSERVED: 'DOG+UAV 空地共视', UAV_BLIND_SPOT: 'UAV 无人机盲区补盲'}
SOURCE_TAGS = {VEHICLE_ONLY: 'DOG', CO_OBSERVED: 'DOG+UAV', UAV_BLIND_SPOT: 'UAV'}
CATEGORY_LABELS = {'person': '行人', 'vehicle': '车辆', 'cyclist': '骑行者'}
VRU_CATEGORIES = frozenset(('person', 'cyclist'))
CO_HOLD_SEC = 0.55
BOX_SIGNS = np.array([(x, y, z) for z in (-.5, .5) for y in (-.5, .5) for x in (-.5, .5)])
BOX_EDGES = tuple((i, i ^ bit) for i in range(8) for bit in (1, 2, 4) if i < i ^ bit)


def categories_compatible(lhs, rhs, distance=0.0, vru_gate=1.0):
    return lhs == rhs or ({lhs, rhs} == VRU_CATEGORIES and distance <= vru_gate)


def _has_visual_evidence(obs):
    return obs is not None and (
        'cam' in obs.modality or obs.modality in ('fused', 'frustum') or obs.bbox is not None
    )


def resolve_category(vehicle, uav, fallback=None):
    if vehicle is None and uav is None:
        return fallback or 'person'
    if vehicle is None:
        return uav.category
    if uav is None:
        return vehicle.category
    if vehicle.category == uav.category:
        return vehicle.category
    veh_vis = _has_visual_evidence(vehicle)
    uav_vis = _has_visual_evidence(uav)
    if veh_vis != uav_vis:
        return vehicle.category if veh_vis else uav.category
    return vehicle.category if vehicle.confidence >= uav.confidence else uav.category


def format_target_badge(target):
    tag = SOURCE_TAGS.get(target.role, target.role)
    cat = CATEGORY_LABELS.get(target.category, target.category)
    return f'[{tag}] {cat} #{target.identity} · {target.confidence:.2f} · {target.distance_m:.1f}m'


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


def observation_pairs(first, second, gate, max_skew=.35, allow_vru=True):
    cost = np.full((len(first), len(second)), 1000.)
    for a, lhs in enumerate(first):
        for b, rhs in enumerate(second):
            skew = abs(lhs.stamp - rhs.stamp)
            if skew > max_skew:
                continue
            distance = math.dist(lhs.box[:2], rhs.box[:2])
            if lhs.category != rhs.category:
                if not (allow_vru and categories_compatible(lhs.category, rhs.category, distance)):
                    continue
                limit = min(gate(lhs.category), gate(rhs.category))
                penalty = .12
            else:
                limit = gate(lhs.category)
                penalty = 0.
            if distance <= limit and abs(lhs.box[2] - rhs.box[2]) < 1.15:
                cost[a, b] = distance + .3 * skew + penalty
    return assignments(cost)


def vehicle_merge(vision, lidar):
    matches = observation_pairs(vision, lidar, lambda _: .9, allow_vru=True)
    consumed_cam = {a for a, _ in matches}
    consumed_lidar = {b for _, b in matches}
    coupled = [replace(lidar[b], category=resolve_category(vision[a], lidar[b]),
                       confidence=1 - (1 - vision[a].confidence) * (1 - lidar[b].confidence),
                       camera=vision[a].camera, bbox=vision[a].bbox, modality='cam+lidar')
               for a, b in matches]
    unpaired = sorted((item for i, item in enumerate(vision) if i not in consumed_cam),
                      key=lambda item: (item.stamp, item.confidence), reverse=True)
    result = [*coupled, *(item for i, item in enumerate(lidar) if i not in consumed_lidar)]
    for item in unpaired:
        if not any(categories_compatible(other.category, item.category, math.dist(other.box[:2], item.box[:2]))
                   and abs(other.stamp - item.stamp) < .3
                   and math.dist(other.box[:3], item.box[:3]) < .55 for other in result):
            result.append(item)
    return tuple(result)


def rescue_weak_lidar_with_2d(weak_lidar, unranged_2d, session):
    if not weak_lidar or not unranged_2d or session is None:
        return (), tuple(weak_lidar)
    cam_models = {}
    for camera, *_ in unranged_2d:
        if camera in cam_models or camera not in session.cameras or session.measurement_errors(camera, 'AT128'):
            continue
        rec = session.cameras[camera]
        cam_models[camera] = (session.transform(camera, 'AT128'), rec.K, rec.D, (rec.width, rec.height))
    if not cam_models:
        return (), tuple(weak_lidar)

    cost = np.full((len(weak_lidar), len(unranged_2d)), 1000.)
    proj_cache = {}
    for w_idx, weak in enumerate(weak_lidar):
        for d_idx, (camera, category, _score, bbox, stamp, _track_id) in enumerate(unranged_2d):
            if camera not in cam_models or abs(weak.stamp - stamp) > .35:
                continue
            if not categories_compatible(weak.category, category, 0.):
                continue
            key = (w_idx, camera)
            if key not in proj_cache:
                optical, k_mat, dist_coeff, dims = cam_models[camera]
                proj_cache[key] = project_box(weak.box, optical, k_mat, dist_coeff, dims)
            projected = proj_cache[key]
            if projected is None:
                continue
            iou = overlap(np.asarray(projected[1]), np.asarray(bbox[:4]))
            if iou >= .20:
                cost[w_idx, d_idx] = (1. - iou) + (.08 if weak.category != category else 0.)

    matched = assignments(cost)
    if not matched:
        return (), tuple(weak_lidar)
    used_weak = {w_idx for w_idx, _ in matched}
    rescued = []
    for w_idx, d_idx in matched:
        weak = weak_lidar[w_idx]
        camera, category, score, bbox, _stamp, _track_id = unranged_2d[d_idx]
        rescued.append(replace(
            weak,
            category=category,
            confidence=1. - (1. - float(score)) * (1. - weak.confidence),
            camera=camera,
            bbox=tuple(bbox[:4]),
            modality='cam+lidar',
        ))
    remaining = tuple(w for idx, w in enumerate(weak_lidar) if idx not in used_weak)
    return tuple(rescued), remaining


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
        if target.role == VEHICLE_ONLY and target.vehicle and target.vehicle.modality == 'lidar':
            return project_box(target.box, optical_from_world, k, distortion, dimensions)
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
    raw_candidates = []
    for index, track in enumerate(detections):
        box = tuple(track['box'][:7])
        if len(box) != 7 or not np.isfinite(box).all() or min(box[3:6]) <= 0:
            continue
        delta = track.get('observation_stamp_s', frame.source_stamp_ns * 1e-9) - frame.source_stamp_ns * 1e-9
        if not -.65 <= delta <= .05:
            continue
        source = track.get('source', 'lidar')
        raw_cat = str(track.get('category', track.get('label', 'person'))).lower()
        category = ('vehicle' if raw_cat in ('car', 'vehicle', 'truck', 'bus')
                    else 'cyclist' if raw_cat in ('cyclist', 'bicycle', 'motorcycle')
                    else 'person')
        raw_candidates.append((
            float(track['score']),
            Observation(transformed_box(box, world_from_ground), category,
                        float(track['score']), frame.capture_monotonic + delta, source,
                        .42 if source == 'frustum' else .20,
                        'uav' if index in mapped_boxes else None, mapped_boxes.get(index), track['id']),
        ))
    raw_candidates.sort(key=lambda pair: pair[0], reverse=True)
    for _, cand in raw_candidates:
        min_sep = 1.5 if cand.category == 'vehicle' else .60
        if any(existing.category == cand.category and math.dist(existing.box[:2], cand.box[:2]) < min_sep
               for existing in observations):
            continue
        observations.append(cand)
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
        self.last_vehicle = self.last_uav = None
        self.hits = 0
        self.confirmed = False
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
            self.signature = signature
            self.hits += 1

        if vehicle is not None:
            self.last_vehicle = vehicle
        elif self.last_vehicle is not None and (now - self.last_vehicle.stamp) > CO_HOLD_SEC:
            self.last_vehicle = None

        if uav is not None:
            self.last_uav = uav
        elif self.last_uav is not None and (now - self.last_uav.stamp) > CO_HOLD_SEC:
            self.last_uav = None

        self.vehicle = vehicle if vehicle is not None else self.last_vehicle
        self.uav = uav if uav is not None else self.last_uav
        self.category = resolve_category(self.vehicle, self.uav, fallback=self.category)
        if self.vehicle is not None and self.uav is not None:
            self.score = 1. - (1. - self.vehicle.confidence) * (1. - self.uav.confidence)
        else:
            self.score = confidence

        if not self.confirmed:
            primary = vehicle or uav
            if (self.vehicle is not None and self.uav is not None) or self.hits >= 2:
                self.confirmed = True
            elif primary is not None and (primary.confidence >= .45 or primary.modality != 'lidar' or uav is not None):
                self.confirmed = True

        self.last_measure = max(obs.stamp for obs in (vehicle, uav) if obs)

    def result(self, now):
        if self.last_vehicle is not None and (now - self.last_vehicle.stamp) > CO_HOLD_SEC:
            self.last_vehicle = None
            if self.vehicle is not None and (now - self.vehicle.stamp) > CO_HOLD_SEC:
                self.vehicle = None
        if self.last_uav is not None and (now - self.last_uav.stamp) > CO_HOLD_SEC:
            self.last_uav = None
            if self.uav is not None and (now - self.uav.stamp) > CO_HOLD_SEC:
                self.uav = None
        if self.vehicle is not None and self.uav is None:
            self.score = self.vehicle.confidence
        elif self.uav is not None and self.vehicle is None:
            self.score = self.uav.confidence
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
        return 1.2 if category == 'person' else 1.4 if category == 'cyclist' else 2.2

    @staticmethod
    def coop_gate(category):
        return .95 if category in VRU_CATEGORIES else 1.65

    @staticmethod
    def group(vehicle, uav, velocity_xy=(0., 0.)):
        if not vehicle or not uav:
            item = vehicle or uav
            return vehicle, uav, item.box, item.std_m, item.confidence
        v_xyz = np.array(vehicle.box[:3], dtype=float)
        u_xyz = np.array(uav.box[:3], dtype=float)
        vx, vy = velocity_xy
        if abs(vx) + abs(vy) > .05:
            dt = float(np.clip(vehicle.stamp - uav.stamp, -.55, .55))
            if dt > 0.:
                u_xyz[0] += vx * dt
                u_xyz[1] += vy * dt
            elif dt < 0.:
                v_xyz[0] -= vx * dt
                v_xyz[1] -= vy * dt
        weights = np.reciprocal(np.square([vehicle.std_m, uav.std_m]))
        xyz = np.average([v_xyz, u_xyz], weights=weights, axis=0)
        anchor = vehicle if 'lidar' in vehicle.modality else uav
        return (vehicle, uav, (*xyz.tolist(), *anchor.box[3:]), float(np.sqrt(1 / weights.sum())),
                1 - (1 - vehicle.confidence) * (1 - uav.confidence))

    def update(self, vehicle, uav, now, weak_vehicle=(), weak_uav=()):
        vehicle = [item for item in vehicle if -.05 <= now - item.stamp <= .65]
        uav = [item for item in uav if -.05 <= now - item.stamp <= .65]
        weak_vehicle = [item for item in weak_vehicle if -.05 <= now - item.stamp <= .65]
        weak_uav = [item for item in weak_uav if -.05 <= now - item.stamp <= .65]

        paired = observation_pairs(vehicle, uav, self.gate, max_skew=.55, allow_vru=True)
        veh_rows, uav_rows = {a for a, _ in paired}, {b for _, b in paired}
        groups = [self.group(vehicle[a], uav[b]) for a, b in paired]

        rem_uav_idx = [i for i in range(len(uav)) if i not in uav_rows]
        used_weak_veh = set()
        if weak_vehicle and rem_uav_idx:
            rem_uav = [uav[i] for i in rem_uav_idx]
            coop_vu = observation_pairs(weak_vehicle, rem_uav, self.coop_gate, max_skew=.55, allow_vru=True)
            for w_i, r_i in coop_vu:
                orig_u = rem_uav_idx[r_i]
                uav_rows.add(orig_u)
                used_weak_veh.add(w_i)
                groups.append(self.group(weak_vehicle[w_i], uav[orig_u]))

        rem_veh_idx = [i for i in range(len(vehicle)) if i not in veh_rows]
        used_weak_uav = set()
        if weak_uav and rem_veh_idx:
            rem_veh = [vehicle[i] for i in rem_veh_idx]
            coop_uv = observation_pairs(rem_veh, weak_uav, self.coop_gate, max_skew=.55, allow_vru=True)
            for r_i, w_i in coop_uv:
                orig_v = rem_veh_idx[r_i]
                veh_rows.add(orig_v)
                used_weak_uav.add(w_i)
                groups.append(self.group(vehicle[orig_v], weak_uav[w_i]))

        rem_wv = [w for i, w in enumerate(weak_vehicle) if i not in used_weak_veh and w.confidence >= .20]
        rem_wu = [w for i, w in enumerate(weak_uav) if i not in used_weak_uav and w.confidence >= .20]
        if rem_wv and rem_wu:
            coop_ww = observation_pairs(rem_wv, rem_wu, lambda _: .85, max_skew=.45, allow_vru=True)
            for w_v, w_u in coop_ww:
                joint_conf = 1. - (1. - rem_wv[w_v].confidence) * (1. - rem_wu[w_u].confidence)
                if joint_conf >= .38:
                    groups.append(self.group(rem_wv[w_v], rem_wu[w_u]))

        groups += [self.group(item, None) for i, item in enumerate(vehicle) if i not in veh_rows]
        groups += [self.group(None, item) for i, item in enumerate(uav) if i not in uav_rows]

        self.tracks = [track for track in self.tracks if now - track.last_measure < .7]
        for track in self.tracks:
            track.predict(now)
        cost = np.full((len(self.tracks), len(groups)), 1000.)
        for row, track in enumerate(self.tracks):
            for col, (vehicle_observation, uav_observation, box, _, _) in enumerate(groups):
                category = resolve_category(vehicle_observation, uav_observation)
                distance = math.dist(track.state[:2], box[:2])
                if categories_compatible(category, track.category, distance) and distance <= self.gate(track.category):
                    penalty = .10 if category != track.category else 0.
                    cost[row, col] = distance + .25 * abs(track.state[2] - box[2]) + penalty
        results = assignments(cost)
        for row, col in results:
            trk = self.tracks[row]
            grp = groups[col]
            if grp[0] is not None and grp[1] is not None and abs(grp[0].stamp - grp[1].stamp) > .02:
                grp = self.group(grp[0], grp[1], tuple(trk.state[3:5]))
            trk.update(grp, now)
        claimed = {col for _, col in results}
        for index, group in enumerate(groups):
            if index in claimed:
                continue
            category = resolve_category(group[0], group[1])
            track = _Track(self.next_id, group[2], category, now)
            track.update(group, now)
            self.tracks.append(track)
            self.next_id += 1
        return tuple(track.result(now) for track in self.tracks if track.confirmed)

    def invalidate_uav(self):
        kept = []
        for track in self.tracks:
            track.uav = track.last_uav = None
            if track.last_vehicle is not None:
                track.vehicle = track.last_vehicle
                track.score = track.vehicle.confidence
                kept.append(track)
        self.tracks = kept
