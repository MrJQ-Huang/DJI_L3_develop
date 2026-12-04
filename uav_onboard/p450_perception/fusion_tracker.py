"""Camera projection, near-field person proposals and 3D track association."""

from dataclasses import dataclass
import math
from pathlib import Path
import tempfile

import cv2
import numpy as np
from scipy import ndimage
from scipy.optimize import linear_sum_assignment
from scipy.spatial.transform import Rotation
import yaml

from pointcloud_prep import yaw_rotation


EXTRINSICS_PATH = Path(__file__).resolve().parent / 'calib' / 'extrinsics.yaml'
OPTICAL_FROM_LIDAR = np.array(((0, -1, 0), (0, 0, -1), (1, 0, 0)))
EDGES = [(i, i ^ bit) for i in range(8) for bit in (1, 2, 4) if i < i ^ bit]
VOXEL_STRUCTURE = ndimage.generate_binary_structure(3, 3)
CORNERS = np.array([(x, y, z) for z in (-0.5, 0.5)
                    for y in (-0.5, 0.5) for x in (-0.5, 0.5)])


def normalize_extrinsics(value):
    result = {}
    for key, limit in (('translation_m', 2), ('rotation_deg', 180)):
        vector = np.asarray(value[key], dtype=float)
        if vector.shape != (3,) or not np.isfinite(vector).all() or np.any(abs(vector) > limit):
            raise ValueError(f'Invalid extrinsics {key}')
        result[key] = vector.tolist()
    return result


def load_extrinsics():
    return normalize_extrinsics(yaml.safe_load(EXTRINSICS_PATH.read_text()))


def save_extrinsics(value):
    value = normalize_extrinsics(value)
    with tempfile.NamedTemporaryFile(mode='w', dir=EXTRINSICS_PATH.parent, delete=False) as temporary:
        yaml.safe_dump(value, temporary, default_flow_style=None)
    Path(temporary.name).replace(EXTRINSICS_PATH)
    return value


def extrinsic_matrix(extrinsics):
    return (OPTICAL_FROM_LIDAR @ Rotation.from_euler('xyz', extrinsics['rotation_deg'],
                                                     degrees=True).as_matrix(),
            np.array(extrinsics['translation_m']))


def box_corners(box):
    return (CORNERS * box[3:6]) @ yaw_rotation(box[6]).T + box[:3]


class Projection:
    def __init__(self, camera, extrinsics, pose):
        self.width, self.height = camera.width, camera.height
        self.matrix = np.asarray(camera.k, dtype=float).reshape(3, 3)
        self.distortion = np.asarray(camera.d) if len(camera.d) in (4, 5, 8, 12, 14) else None
        rotation, translation = extrinsic_matrix(extrinsics)
        level = np.asarray(pose['level_from_lidar'])
        self.rotation = rotation @ level.T
        self.translation = translation - self.rotation @ [0, 0, pose['uav_height_m']]

    def project(self, xyz):
        optical = np.asarray(xyz) @ self.rotation.T + self.translation
        depths = optical[:, 2]
        valid = np.isfinite(optical).all(axis=1) & (depths > 0.07)
        uv = np.full((len(optical), 2), np.nan)
        if valid.any():
            uv[valid] = cv2.projectPoints(optical[valid], np.zeros(3), np.zeros(3),
                                          self.matrix, self.distortion)[0][:, 0]
        return uv, depths

    def bounds(self, box):
        uv, depth = self.project(box_corners(box))
        valid = uv[depth > 0.07]
        if not len(valid):
            return None
        low = np.maximum(valid.min(axis=0), 0)
        high = np.minimum(valid.max(axis=0), [self.width - 1, self.height - 1])
        if np.any(high <= low):
            return None
        return np.r_[low, high]


def inside(uv, rectangle, fraction):
    center = (rectangle[:2] + rectangle[2:4]) / 2
    half = (rectangle[2:4] - rectangle[:2]) * fraction / 2
    return (np.abs(uv - center) <= half).all(axis=-1)


def iou(a, b):
    overlap = np.maximum(np.minimum(a[2:4], b[2:4]) - np.maximum(a[:2], b[:2]), 0).prod()
    return overlap / max((a[2:4] - a[:2]).prod() + (b[2:4] - b[:2]).prod() - overlap, 1)


def assign(cost):
    if not cost.size:
        return []
    rows, columns = linear_sum_assignment(cost)
    return [(r, c) for r, c in zip(rows, columns) if cost[r, c] < 1000]


@dataclass
class Proposal:
    box: np.ndarray
    source: str
    strict: bool = False


class GeometricClusterAssistor:
    def detect(self, points):
        radius = np.hypot(points[:, 0], points[:, 1])
        xyz = points[(radius >= 0.35) & (radius <= 5) & (points[:, 2] >= 0.15) &
                     (points[:, 2] <= 2.05), :3]
        if len(xyz) < 15:
            return []
        voxel_size = 0.06
        index = np.floor(xyz / voxel_size).astype(np.int32)
        index -= index.min(axis=0)
        voxels = np.zeros(tuple(index.max(axis=0) + 3), dtype=bool)
        x, y, z = (index + 1).T
        # Cross-shaped dilation bridges sparse MID-360S sweep samples.
        for dx, dy, dz in ((0, 0, 0), (1, 0, 0), (-1, 0, 0), (0, 1, 0),
                           (0, -1, 0), (0, 0, 1), (0, 0, -1)):
            voxels[x + dx, y + dy, z + dz] = True
        labels, _ = ndimage.label(voxels, structure=VOXEL_STRUCTURE)
        point_labels = labels[x, y, z]
        order = np.argsort(point_labels, kind='stable')
        boundaries = np.flatnonzero(np.diff(point_labels[order])) + 1
        proposals = []
        for members in np.split(order, boundaries):
            if len(members) < 15:
                continue
            cluster = xyz[members]
            low, high = cluster.min(axis=0), cluster.max(axis=0)
            span = high - low
            if np.max(span[:2]) > 1.3:
                continue
            diameter = np.linalg.norm(span[:2])
            if not 0.22 <= diameter <= 0.95 or not (0.75 <= span[2] <= 2 or high[2] > 0.9):
                continue
            slices = np.unique(np.floor(cluster[:, 2] / 0.12)).size
            strict = (span[2] >= 1.0 and low[2] <= 0.55 and span[2] / diameter >= 1.65
                      and slices >= 7 and len(members) >= 30)
            base = max(0, float(low[2]) - 0.15)
            center = (low + high) / 2
            center[2] = (base + high[2]) / 2
            proposals.append(Proposal(np.r_[center, np.maximum(span[:2], 0.28),
                                             high[2] - base, 0, 0.40 if strict else 0.25],
                                      'lidar', bool(strict)))
        return proposals


class CrossModalFuser:
    def detect(self, boxes, geometry, points, rgb, projection, lidar_conf, rgb_conf, tracks=()):
        neural = [Proposal(np.array(box, dtype=float), 'lidar') for box in boxes]
        predictions = np.array([track.state[:2] for track in tracks if track.confirmed])
        independent = []
        for proposal in geometry:
            overlaps = [item for item in neural if np.linalg.norm(item.box[:2] - proposal.box[:2]) <= 0.48]
            if overlaps:
                closest = min(overlaps, key=lambda item: np.linalg.norm(item.box[:2] - proposal.box[:2]))
                corroborated = proposal.strict or self.near_confirmed(proposal, predictions)
                if closest.box[7] < lidar_conf and corroborated:
                    closest.box[7] = min(0.99, max(lidar_conf, closest.box[7] + 0.12))
            else:
                independent.append(proposal)
        candidates = neural + independent
        if projection is None or not len(rgb):
            return self.deduplicate(self.unmatched(candidates, independent, lidar_conf, predictions, projection))
        rgb = np.asarray(rgb)
        rectangles = [projection.bounds(item.box) for item in candidates]
        costs = np.full((len(candidates), len(rgb)), 1000.0)
        for row, (candidate, rectangle) in enumerate(zip(candidates, rectangles)):
            if rectangle is None:
                continue
            center, _ = projection.project(candidate.box[None, :3])
            for col, target in enumerate(rgb):
                overlap = iou(rectangle, target)
                if overlap >= 0.25 or inside(center, target, 0.80)[0]:
                    distance = np.linalg.norm(((rectangle[:2] + rectangle[2:4]) / 2 - (target[:2] + target[2:4]) / 2)
                                              / np.maximum(target[2:4] - target[:2], 1))
                    costs[row, col] = (1 - overlap) + min(float(distance), 1) + (0.20 if row >= len(neural) else 0)
        selected = []
        pairs = assign(costs)
        matched_rows, matched_cols = map(set, zip(*pairs)) if pairs else (set(), set())
        for row, col in pairs:
            item = candidates[row]
            box = item.box.copy()
            box[7] = 1 - (1 - rgb[col, 4]) * (1 - box[7])
            selected.append(Proposal(box, 'fused' if row < len(neural) else 'frustum'))
        selected += self.unmatched([item for i, item in enumerate(candidates) if i not in matched_rows],
                                   independent, lidar_conf, predictions, projection)
        if len(matched_cols) < len(rgb):
            self.lift(selected, rgb, matched_cols, points, projection, rgb_conf)
        return self.deduplicate(selected)

    @staticmethod
    def near_confirmed(item, predictions):
        return len(predictions) and np.min(np.linalg.norm(predictions - item.box[:2], axis=1)) < 0.55

    @staticmethod
    def unmatched(candidates, geometry, confidence, predictions, projection=None):
        geometry_ids = {id(item) for item in geometry}
        result = []
        for item in candidates:
            if id(item) in geometry_ids:
                tracked = CrossModalFuser.near_confirmed(item, predictions)
                if tracked or (item.strict and (projection is None or projection.bounds(item.box) is None)):
                    result.append(item)
            elif item.box[7] >= confidence:
                base = item.box[2] - item.box[5] / 2
                if -0.38 <= base <= 0.58 and 0.65 <= item.box[5] <= 2.35:
                    result.append(item)
        return result

    @staticmethod
    def lift(selected, rgb, matched, points, projection, confidence):
        subset = points[(points[:, 2] >= 0.15) & (points[:, 2] <= 2.05), :3]
        uv, depth = projection.project(subset)
        for index, rectangle in enumerate(rgb):
            if index in matched or rectangle[4] < max(confidence, 0.45):
                continue
            mask = inside(uv, rectangle, 0.60) & (depth > 0.35)
            if np.count_nonzero(mask) < 10:
                continue
            threshold = np.quantile(depth[mask], 0.35)
            nearest = mask & (depth <= threshold + 1e-5)
            reference = subset[nearest]
            if len(reference) < 5 or np.ptp(reference[:, 2]) < 0.15:
                continue
            center = np.median(reference, axis=0)
            center[2] = np.clip(center[2], 0.75, 1.2)
            box = np.r_[center, 0.65, 0.65, 1.70, 0, rectangle[4] * 0.85]
            selected.append(Proposal(box, 'frustum'))

    @staticmethod
    def deduplicate(candidates):
        ordered = sorted(candidates, key=lambda item: (item.source == 'fused', item.box[7]), reverse=True)
        unique = []
        for item in ordered:
            if not any(np.linalg.norm(item.box[:2] - other.box[:2]) < 0.3 for other in unique):
                unique.append(item)
        return unique


class Track:
    def __init__(self, identity, proposal):
        self.id = identity
        self.state = np.r_[proposal.box[:3], 0., 0., 0.]
        self.covariance = np.diag([0.09] * 3 + [1.0] * 3)
        self.shape = proposal.box[3:7].copy()
        self.score = float(proposal.box[7])
        self.source = proposal.source
        self.misses = 0
        self.hits = 1
        self.confirmed = self.source == 'fused' and self.score >= 0.70

    def predict(self, dt, rotation):
        rotate = np.zeros((6, 6))
        rotate[:3, :3] = rotate[3:, 3:] = rotation
        transition = np.eye(6)
        transition[:3, 3:] = np.eye(3) * dt
        transform = transition @ rotate
        self.state = transform @ self.state
        self.covariance = transform @ self.covariance @ transform.T + np.diag(
            [0.04 * dt] * 3 + [0.35 * dt] * 3)
        self.shape[3] += math.atan2(rotation[1, 0], rotation[0, 0])

    def update(self, proposal):
        box = proposal.box
        noise = np.eye(3) * (0.13 if proposal.source == 'frustum' else 0.045)
        gain = np.linalg.solve(self.covariance[:3, :3] + noise, self.covariance[:3, :]).T
        self.state += gain @ (box[:3] - self.state[:3])
        self.covariance -= gain @ self.covariance[:3, :]
        self.shape[:3] = 0.65 * self.shape[:3] + 0.35 * box[3:6]
        delta = (box[6] - self.shape[3] + math.pi / 2) % math.pi - math.pi / 2
        self.shape[3] += 0.35 * delta
        self.score = 0.65 * self.score + 0.35 * float(box[7])
        self.source = proposal.source
        self.misses = 0
        self.hits += 1
        self.confirmed = self.confirmed or self.hits >= 2

    def output(self):
        x, y, z, vx, vy, _ = self.state
        return dict(id=self.id, x=float(x), y=float(y), z=float(z),
                    **dict(zip(('l', 'w', 'h', 'yaw'), self.shape.tolist())),
                    box=np.r_[self.state[:3], self.shape, self.score].tolist(),
                    source=self.source, score=self.score, vx=float(vx), vy=float(vy),
                    distance_m=math.hypot(x, y), bearing_deg=math.degrees(math.atan2(y, x)),
                    speed_mps=math.hypot(vx, vy), predicted=bool(self.misses))


class Track3DManager:
    def __init__(self):
        self.tracks = []
        self.next_id = 1
        self.last_time = None
        self.last_yaw = 0.0

    def update(self, proposals, timestamp, yaw):
        if self.last_time is not None and timestamp - self.last_time > 0.75:
            self.tracks.clear()
        dt = np.clip(timestamp - self.last_time, 0.02, 0.5) if self.last_time is not None else 0.1
        rotation = yaw_rotation(self.last_yaw - yaw)
        self.last_time, self.last_yaw = timestamp, yaw
        for track in self.tracks:
            track.predict(dt, rotation)
        costs = np.full((len(self.tracks), len(proposals)), 1000.0)
        for row, track in enumerate(self.tracks):
            for col, proposal in enumerate(proposals):
                distance = np.linalg.norm(track.state[:2] - proposal.box[:2])
                if distance <= 1.2:
                    costs[row, col] = distance + 0.25 * abs(track.state[2] - proposal.box[2])
        pairs = assign(costs)
        rows, cols = map(set, zip(*pairs)) if pairs else (set(), set())
        for row, col in pairs:
            self.tracks[row].update(proposals[col])
        for index, track in enumerate(self.tracks):
            if index not in rows:
                track.misses += 1
        self.tracks = [track for track in self.tracks if track.misses <= (4 if track.confirmed else 0)]
        for index, proposal in enumerate(proposals):
            if index not in cols:
                self.tracks.append(Track(self.next_id, proposal))
                self.next_id += 1
        return [track.output() for track in self.tracks if track.confirmed]
