"""Gravity-constrained room registration and bounded odometry correction."""

from collections import deque
from dataclasses import dataclass, replace
import math

import numpy as np
from scipy import ndimage, signal
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation


def rigid(rotation=None, translation=None):
    result = np.eye(4)
    if rotation is not None:
        result[:3, :3] = rotation
    if translation is not None:
        result[:3, 3] = translation
    return result


def inverse(matrix):
    rotation = matrix[:3, :3].T
    return rigid(rotation, -rotation @ matrix[:3, 3])


def transform_points(matrix, points):
    result = points.astype(np.result_type(points.dtype, np.float32), copy=True)
    result[:, :3] = points[:, :3] @ matrix[:3, :3].T + matrix[:3, 3]
    return result


def yaw_transform(x=0., y=0., z=0., yaw_deg=0.):
    return rigid(Rotation.from_euler('z', yaw_deg, degrees=True).as_matrix(), (x, y, z))


def downsample(points, step, limit=None):
    if not len(points):
        return points
    keys = np.floor(points[:, :3] / step).astype(np.int32)
    _, indices = np.unique(keys, axis=0, return_index=True)
    if limit is not None and len(indices) > limit:
        indices = indices[np.linspace(0, len(indices) - 1, limit, dtype=int)]
    return points[indices]


def static_mask(points, boxes, margin=.20):
    valid = np.isfinite(points[:, :3]).all(axis=1)
    for box in boxes:
        center, size, yaw = np.asarray(box[:3]), np.asarray(box[3:6]), float(box[6])
        local = (points[:, :3] - center) @ yaw_transform(yaw_deg=np.degrees(yaw))[:3, :3]
        valid &= ~np.all(np.abs(local) <= size / 2 + margin, axis=1)
    return valid


def floor_transform(points):
    x = points[np.isfinite(points[:, :3]).all(axis=1), :3]
    x = x[(np.linalg.norm(x[:, :2], axis=1) < 18) & (x[:, 2] < .3)]
    x = downsample(x, .18, 14_000)
    if len(x) < 25:
        raise ValueError('地面点不足')
    low = np.quantile(x[:, 2], .30)
    candidates = x[x[:, 2] < low + .45]
    rng = np.random.default_rng(450)
    choices = candidates[rng.integers(0, len(candidates), (150, 3))]
    first, second = choices[:, 1] - choices[:, 0], choices[:, 2] - choices[:, 0]
    normal = np.cross(first, second)
    norm = np.linalg.norm(normal, axis=1)
    good = (norm > .025) & (np.abs(normal[:, 2]) >= .85 * norm)
    normal, origins = normal[good], choices[good, 0]
    if not len(normal):
        raise ValueError('无法拟合车端地面')
    normal /= np.linalg.norm(normal, axis=1, keepdims=True)
    offset = -np.sum(normal * origins, axis=1)
    hits = abs(candidates @ normal.T + offset) < .06
    best = hits[:, hits.sum(axis=0).argmax()]
    if np.count_nonzero(best) < 20:
        raise ValueError('车端地面内点不足')
    surface = candidates[best]
    origin = surface.mean(axis=0)
    _, _, frame = np.linalg.svd(surface - origin, full_matrices=False)
    up = frame[-1] * (1 if frame[-1, 2] > 0 else -1)
    forward = np.array([1., 0., 0.]) - up * up[0]
    forward /= np.linalg.norm(forward)
    return rigid(np.array((forward, np.cross(up, forward), up)), [0., 0., -up @ origin])


class VehicleStaticReference:
    def __init__(self, frames=10):
        self.frames = frames
        self.pending = []
        self._pending_primary = []
        self._ray_ranges = None
        self.world_from_lidar = None
        self.points = None
        self.target = None
        self.tree = None
        self.normals = None

    def add(self, points, boxes=(), secondary=None):
        if self.ready:
            return True
        primary = points[static_mask(points, boxes)]
        frame = primary
        if secondary is not None:
            frame = np.concatenate((frame, secondary[static_mask(secondary, boxes)]), axis=0)
        if len(frame):
            self.pending.append(downsample(frame, .075, 36_000))
            self._pending_primary.append(self.pending[-1] if secondary is None
                                         else downsample(primary, .075, 36_000))
        if len(self.pending) < self.frames:
            return False
        try:
            self.world_from_lidar = floor_transform(np.concatenate(self.pending))
        except ValueError:
            self.pending.pop(0)
            self._pending_primary.pop(0)
            return False
        rotated = [transform_points(self.world_from_lidar, cloud) for cloud in self.pending]
        frames = [downsample(points, .10) for points in rotated]
        all_points = np.concatenate(frames)
        keys = np.floor(all_points[:, :3] / .10).astype(np.int32)
        _, selected, counts = np.unique(keys, axis=0, return_index=True, return_counts=True)
        steady = all_points[selected[counts >= min(3, self.frames)]]
        self.points = steady if len(steady) >= 80 else all_points[selected]
        self.points = self.points[(self.points[:, 2] >= -.08) & (self.points[:, 2] <= 3.6)]
        self.target = downsample(self.points, .10)[:, :3]
        if len(self.target) < 30:
            self.points = self.target = None
            self.pending.pop(0)
            self._pending_primary.pop(0)
            return False
        self.tree = cKDTree(self.target)
        neighbors = self.tree.query(self.target, k=min(12, len(self.target)), workers=2)[1]
        support = self.target[neighbors]
        support -= support.mean(axis=1, keepdims=True)
        self.normals = np.linalg.eigh(np.swapaxes(support, 1, 2) @ support)[1][:, :, 0]
        rays = transform_points(self.world_from_lidar, np.concatenate(self._pending_primary))
        azimuth, elevation, distance = self._ray_bins(rays)
        ranges = np.zeros((180, 90))
        np.maximum.at(ranges, (azimuth, elevation), distance)
        self._ray_ranges = ndimage.maximum_filter(ranges, size=3, mode=('wrap', 'nearest'))
        self.pending.clear()
        self._pending_primary.clear()
        return True

    def _ray_bins(self, points):
        rays = points[:, :3] - self.world_from_lidar[:3, 3]
        planar = np.hypot(rays[:, 0], rays[:, 1])
        azimuth = ((np.degrees(np.arctan2(rays[:, 1], rays[:, 0])) + 180.) / 2).astype(int) % 180
        elevation = np.clip(((np.degrees(np.arctan2(rays[:, 2], planar)) + 90.) / 2).astype(int), 0, 89)
        return azimuth, elevation, np.hypot(planar, rays[:, 2])

    def potentially_visible(self, points):
        visible = (points[:, 0] >= -.15) & (abs(points[:, 1]) <= 1.82 * points[:, 0] + .4)
        if self._ray_ranges is not None:
            azimuth, elevation, distance = self._ray_bins(points)
            limit = self._ray_ranges[azimuth, elevation]
            # Farthest neighboring return is conservative at obstacle boundaries.
            # An empty ray conveys no occlusion evidence and still counts.
            visible &= (limit == 0) | (distance <= limit + np.maximum(.30, .035 * limit))
        return visible

    @property
    def ready(self):
        return self.tree is not None


def ground_from_odometry(metadata):
    odom = metadata.get('odom') or {}
    if not (metadata.get('registration_cloud') and odom.get('valid') and not odom.get('degenerated')):
        return None
    world_from_body = rigid(Rotation.from_quat(odom['quat_xyzw']).as_matrix(), odom['pos_m'])
    body_from_ground = np.asarray(odom['body_from_ground_frame'])
    if body_from_ground.shape != (4, 4) or not np.isfinite(body_from_ground).all():
        return None
    rotation = body_from_ground[:3, :3]
    if (not np.allclose(body_from_ground[3], [0., 0., 0., 1.])
            or not np.allclose(rotation.T @ rotation, np.eye(3), atol=.002)
            or np.linalg.det(rotation) < .99 or not np.isfinite(world_from_body).all()):
        return None
    return world_from_body @ body_from_ground, int(odom['reset_id'])


class UavSubmapBuilder:
    def __init__(self, frames=10, stationary=False):
        self.frames = deque(maxlen=frames)
        self.stationary = stationary
        self.canonical_from_odom = None
        self.reset_id = None
        self.last_stamp = None

    def push(self, points, metadata, stamp):
        pose = ground_from_odometry(metadata)
        if pose is None:
            if not self.stationary or metadata.get('odom'):
                return None
            pose = np.eye(4), -1
        world_from_ground, identity = pose
        if self.reset_id != identity:
            self.frames.clear()
            self.canonical_from_odom = None
            self.last_stamp = None
            self.reset_id = identity
        if self.last_stamp is not None and stamp <= self.last_stamp:
            return None
        if self.canonical_from_odom is None:
            if identity != -1 and not metadata.get('pose', {}).get('floor_valid'):
                return None
            self.canonical_from_odom = inverse(world_from_ground)
        transform = self.canonical_from_odom @ world_from_ground
        boxes = [track['box'] for track in metadata.get('tracks_3d', ())]
        clean = downsample(points[static_mask(points, boxes)], .10, 9_000)
        self.frames.append(transform_points(transform, clean))
        self.last_stamp = stamp
        return transform

    def points(self):
        if not self.frames:
            return np.empty((0, 3))
        return downsample(np.concatenate(self.frames), .10, 15_000)


@dataclass(frozen=True)
class Alignment:
    matrix: np.ndarray
    residual_m: float
    inlier_ratio: float
    minimum_eigenvalue: float
    mode: str = 'auto'

    @property
    def valid(self):
        return self.inlier_ratio >= .45 and self.minimum_eigenvalue >= 1e-5 and self.residual_m < .12

    @property
    def valid_with_manual_seed(self):
        return self.inlier_ratio >= .28 and self.minimum_eigenvalue >= 1e-7 and self.residual_m < .15


def refine_point_to_plane(ref, source, initial, iterations=18):
    source = downsample(source, .09, 6200)[:, :3]
    matrix = np.array(initial, dtype=float, copy=True)
    eig = 0.
    if not len(source):
        return Alignment(matrix, float('inf'), 0., 0.)
    for iteration in range(iterations):
        points = transform_points(matrix, source)
        gate = .52 if iteration < 4 else (.27 if iteration < 7 else .17)
        distance, index = ref.tree.query(points, distance_upper_bound=gate)
        keep = distance < gate
        if np.count_nonzero(keep) < 30:
            break
        x, normals = points[keep], ref.normals[index[keep]]
        error = np.sum((x - ref.target[index[keep]]) * normals, axis=1)
        weights = np.sqrt(np.minimum(1., .055 / np.maximum(abs(error), 1e-8)))
        basis = np.column_stack((np.cross(x, normals), normals)) * weights[:, None]
        update = np.linalg.lstsq(basis, -error * weights, rcond=1e-5)[0]
        if not np.isfinite(update).all():
            break
        eig = float(np.linalg.eigvalsh(basis.T @ basis / len(x))[0])
        matrix = rigid(Rotation.from_rotvec(update[:3]).as_matrix(), update[3:]) @ matrix
        if iteration >= 7 and np.linalg.norm(update) < .0003:
            break
    points = transform_points(matrix, source)
    distance, index = ref.tree.query(points, distance_upper_bound=.12)
    non_floor = points[:, 2] > .18
    visible = non_floor & ref.potentially_visible(points)
    match = non_floor & (distance < .12)
    assess = visible | match
    if np.count_nonzero(match) < 25:
        return Alignment(matrix, float('inf'), 0., eig)
    residuals = ((points[match] - ref.target[index[match]]) * ref.normals[index[match]]).sum(axis=1)
    return Alignment(matrix, float(np.sqrt(np.mean(residuals**2))), float(match.sum() / assess.sum()), eig)


def grid(points, step):
    cell = np.floor(points[:, :3] / [step, step, .55]).astype(np.int32)
    cell[:, 2] = np.clip(cell[:, 2], 0, 6)
    start = cell[:, :2].min(axis=0)
    end = cell[:, :2].max(axis=0)
    xy = cell[:, :2] - start
    shape = tuple(end - start + 1)
    if max(shape) > 350:
        raise ValueError('配准点云超出室内体素搜索范围')
    image = np.zeros((7, *shape), np.float32)
    image[cell[:, 2], xy[:, 0], xy[:, 1]] = 1
    return image, start


class GravityConstrainedBBS3D:
    """Yaw sweep with correlations on the coarse level and bounded fine search."""

    def __init__(self, bounds=((-15., 20.), (-15., 15.)), candidates=4, angle_step=5):
        self.bounds = np.asarray(bounds)
        self.candidates = candidates
        self.angle_step = angle_step

    def hypotheses(self, reference, source):
        src = downsample(source[(source[:, 2] > .18) & (source[:, 2] <= 3.6)], .17, 2600)[:, :3]
        tgt = reference.target[(reference.target[:, 2] > .18) & (reference.target[:, 2] <= 3.6)]
        if len(src) < 25 or len(tgt) < 25:
            return []
        coarse = .40
        target, origin = grid(tgt, coarse)
        coarse_pool = []
        for yaw in range(-180, 180, self.angle_step):
            rot = yaw_transform(yaw_deg=yaw)[:3, :3]
            cloud, source_origin = grid(src @ rot.T, coarse)
            scores = signal.fftconvolve(target, cloud[:, ::-1, ::-1], axes=(1, 2)).sum(axis=0)
            shifts = origin - source_origin - np.asarray(cloud.shape[1:]) + 1
            low = np.maximum(0, np.ceil(self.bounds[:, 0] / coarse).astype(int) - shifts)
            high = np.minimum(scores.shape, np.floor(self.bounds[:, 1] / coarse).astype(int) - shifts + 1)
            area = scores[low[0]:high[0], low[1]:high[1]]
            if area.size == 0:
                continue
            top = np.argpartition(area.ravel(), -min(4, area.size))[-min(4, area.size):]
            for row, col in zip(*np.unravel_index(top, area.shape)):
                xy = coarse * (np.array([row, col]) + low + shifts)
                coarse_pool.append((float(area[row, col]), xy[0], xy[1], float(yaw)))
        seeds = self._diverse(coarse_pool, max(15, self.candidates * 4), .48, 8)
        for step, step_yaw in ((.20, 2.5), (.10, 1.25)):
            occupancy, origin = grid(tgt, step)
            occupied = occupancy.astype(bool)
            # Dilation bounds the score in adjacent translation cells before issuing exact queries.
            upper = ndimage.maximum_filter(occupied, size=(1, 3, 3), mode='constant')
            children = []
            for _, x, y, yaw in seeds:
                for new_yaw in (yaw - step_yaw, yaw, yaw + step_yaw):
                    coords = src @ yaw_transform(yaw_deg=new_yaw)[:3, :3].T
                    for dx in (-step, 0., step):
                        for dy in (-step, 0., step):
                            xy = np.floor((coords[:, :2] + [x + dx, y + dy]) / step).astype(int) - origin
                            z = np.clip(np.floor(coords[:, 2] / .55).astype(int), 0, 6)
                            keep = ((xy >= 0) & (xy < occupied.shape[1:])).all(axis=1)
                            idx = (z[keep], xy[keep, 0], xy[keep, 1])
                            if not np.count_nonzero(upper[idx]):
                                continue
                            score = int(np.count_nonzero(occupied[idx]))
                            children.append((score, x + dx, y + dy, new_yaw))
            seeds = self._diverse(children, max(10, 2 * self.candidates), step * 1.6, step_yaw * 1.4)
        return [yaw_transform(x, y, yaw_deg=yaw) for _, x, y, yaw in seeds[:self.candidates]]

    @staticmethod
    def _diverse(samples, count, xy_gap, yaw_gap):
        selected = []
        for value in sorted(samples, key=lambda row: row[0], reverse=True):
            _, x, y, angle = value
            if any(math.hypot(x - u, y - v) < xy_gap and abs((angle - other + 180) % 360 - 180) < yaw_gap
                   for _, u, v, other in selected):
                continue
            selected.append(value)
            if len(selected) >= count:
                break
        return selected

    def align(self, reference, source, initial=None, *, guided=False):
        seeds = self.hypotheses(reference, source) if initial is None else [initial]
        candidates = [refine_point_to_plane(reference, source, transform) for transform in seeds]
        candidates = [candidate for candidate in candidates
                      if (candidate.valid_with_manual_seed if guided else candidate.valid)]
        if not candidates:
            return None
        winner = min(candidates, key=lambda value: value.residual_m + .065 * (1 - value.inlier_ratio))
        for value in candidates:
            relative = inverse(winner.matrix) @ value.matrix
            different = (np.linalg.norm(relative[:3, 3]) > .55
                         or Rotation.from_matrix(relative[:3, :3]).magnitude() > np.deg2rad(22))
            if (different and value.inlier_ratio >= winner.inlier_ratio - .04
                    and value.residual_m < winner.residual_m + .008):
                return None
        return replace(winner, mode='guided') if guided else winner


def smooth_se3(previous, updated, amount=.35):
    delta = inverse(previous) @ updated
    axis = Rotation.from_matrix(delta[:3, :3]).as_rotvec()
    theta = np.linalg.norm(axis)
    skew = np.array([[0., -axis[2], axis[1]], [axis[2], 0., -axis[0]], [-axis[1], axis[0], 0.]])
    def jacobian(angle, cross):
        if angle < 1e-6:
            return np.eye(3) + cross / 2 + cross @ cross / 6
        return np.eye(3) + (1 - np.cos(angle)) / angle**2 * cross + (angle - np.sin(angle)) / angle**3 * (cross @ cross)
    tangent = np.linalg.solve(jacobian(theta, skew), delta[:3, 3])
    small = rigid(Rotation.from_rotvec(axis * amount).as_matrix(),
                  jacobian(theta * amount, skew * amount) @ (tangent * amount))
    return previous @ small


class RegistrationEngine:
    """One background alignment at a time; the last accepted pose drives live frames."""

    def __init__(self, reference=None, stationary=False, matcher=None):
        from concurrent.futures import ThreadPoolExecutor

        self.reference = reference or VehicleStaticReference()
        self.submap = UavSubmapBuilder(stationary=stationary)
        self.matcher = matcher or GravityConstrainedBBS3D()
        self.executor = ThreadPoolExecutor(max_workers=1, thread_name_prefix='AirGround alignment')
        self.state = 'WAITING'
        self.alignment = None
        self.latest_pose = None
        self.last_valid = None
        self.last_start = -math.inf
        self.last_search_pose = None
        self.manual = None
        self.force_manual = False
        self.generation = 0
        self.future = None

    def reseed(self, initial=None, *, force=False):
        self.generation += 1
        self.alignment = None
        self.manual = initial
        self.force_manual = initial is not None and force
        self.last_start = -math.inf
        self.state = 'RELOCALIZING' if self.reference.ready else 'WAITING'

    def add_uav(self, frame, now):
        previous = self.submap.reset_id
        incoming = (frame.metadata.get('odom') or {}).get('reset_id')
        if previous is not None and incoming is not None and incoming != previous:
            self.submap.frames.clear()
            self.submap.canonical_from_odom = self.submap.last_stamp = self.latest_pose = None
            self.submap.reset_id = incoming
            self.reseed()
        pose = self.submap.push(frame.value, frame.metadata, frame.capture_monotonic)
        if incoming is None and previous is not None and self.submap.reset_id != previous:
            self.latest_pose = None
            self.reseed()
        if pose is not None:
            self.latest_pose = pose
            self.last_valid = now
        self.tick(now)
        if pose is not None and self.state == 'LOCKED':
            return self.alignment.matrix @ pose
        return None

    def tick(self, now):
        if self.last_valid is not None and now - self.last_valid > .65 and self.state != 'DEGRADED':
            self.reseed(self.manual, force=self.force_manual)
            self.state = 'DEGRADED'
        if self.future is not None and self.future[1].done():
            generation, job = self.future
            self.future = None
            if generation == self.generation:
                result = job.result()
                self.manual = None
                if result is None:
                    self.reseed()
                    self.last_start = now
                    self.state = 'RELOCALIZING'
                else:
                    if self.alignment is not None:
                        result = replace(result, matrix=smooth_se3(self.alignment.matrix, result.matrix))
                    self.alignment = result
                    self.state = 'LOCKED'
        if (not self.reference.ready or self.latest_pose is None or self.last_valid is None
                or now - self.last_valid > .65):
            return
        if self.force_manual:
            self.alignment = Alignment(self.manual, math.inf, 0., 0., 'forced')
            self.manual, self.force_manual = None, False
            self.state = 'LOCKED'
            return
        if self.future is not None or (self.alignment is not None and self.alignment.mode == 'forced'):
            return
        interval = now - self.last_start
        moved = self.last_search_pose is None or (
            np.linalg.norm(self.latest_pose[:3, 3] - self.last_search_pose[:3, 3]) > .2 or
            Rotation.from_matrix(self.latest_pose[:3, :3] @ self.last_search_pose[:3, :3].T).magnitude()
            > np.deg2rad(4))
        if interval < .2 or (interval < .42 and not moved):
            return
        if len(self.submap.frames) < 3 and self.manual is None:
            return
        initial = self.alignment.matrix if self.alignment else self.manual
        guided = self.manual is not None or (self.alignment is not None and self.alignment.mode == 'guided')
        self.last_search_pose = self.latest_pose
        self.last_start = now
        if self.alignment is None:
            self.state = 'SEARCHING'
        source = self.submap.points()
        options = {'guided': True} if guided else {}
        self.future = (self.generation, self.executor.submit(self.matcher.align, self.reference, source, initial,
                                                            **options))

    def world_from_ground(self):
        if self.state == 'LOCKED' and self.latest_pose is not None:
            return self.alignment.matrix @ self.latest_pose
        return None

    def close(self):
        self.executor.shutdown(wait=True, cancel_futures=True)
