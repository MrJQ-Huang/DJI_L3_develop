"""Gravity-constrained room registration and bounded odometry correction."""

from __future__ import annotations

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
        hx, hy, hz = box[3] * .5 + margin, box[4] * .5 + margin, box[5] * .5 + margin
        dz = np.abs(points[:, 2] - box[2])
        cand = dz <= hz
        if not np.any(cand):
            continue
        c, s = math.cos(float(box[6])), math.sin(float(box[6]))
        dx = points[cand, 0] - box[0]
        dy = points[cand, 1] - box[1]
        hit = (np.abs(c * dx + s * dy) <= hx) & (np.abs(-s * dx + c * dy) <= hy)
        if np.any(hit):
            valid[np.flatnonzero(cand)[hit]] = False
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
    def __init__(self, frames=6, omnidirectional=True, max_radius_m=16.5):
        self.frames = frames
        self.omnidirectional = omnidirectional
        self.max_radius_m = max_radius_m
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
        r_ok = np.isfinite(points[:, :3]).all(axis=1) & (np.hypot(points[:, 0], points[:, 1]) <= self.max_radius_m)
        points = points[r_ok]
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
        active_elev = np.flatnonzero(ranges.max(axis=0) > 0)
        self._elev_bounds = (int(active_elev[0]), int(active_elev[-1])) if len(active_elev) else (0, 89)
        self._ray_ranges = ndimage.maximum_filter(ranges, size=3, mode=('wrap', 'nearest'))
        self._last_extend_xy = (0., 0.)
        self.pending.clear()
        self._pending_primary.clear()
        return True

    def extend(self, world_points, boxes=(), center_xy=None, min_move_m=2.8, max_points=48_000):
        """Incrementally expand static reference as the ground robot moves so separated reunions can refine."""
        if not self.ready or world_points is None or len(world_points) < 40:
            return False
        if center_xy is None:
            center_xy = (0., 0.)
        cx, cy = float(center_xy[0]), float(center_xy[1])
        lx, ly = getattr(self, '_last_extend_xy', (0., 0.))
        if math.hypot(cx - lx, cy - ly) < min_move_m:
            return False
        pts = world_points[np.isfinite(world_points[:, :3]).all(axis=1)]
        dx = pts[:, 0] - cx
        dy = pts[:, 1] - cy
        near = (dx * dx + dy * dy <= self.max_radius_m * self.max_radius_m) & (pts[:, 2] >= -.25) & (pts[:, 2] <= 8.0)
        pts = pts[near]
        if len(pts) < 40:
            return False
        pts = pts[static_mask(pts, boxes)]
        if len(pts) < 30:
            return False
        fresh = downsample(pts, .12, 12_000)[:, :3]
        merged = downsample(np.concatenate((self.target, fresh), axis=0), .12)
        if len(merged) > max_points:
            d2 = (merged[:, 0] - cx) ** 2 + (merged[:, 1] - cy) ** 2
            keep_idx = np.argpartition(d2, max_points)[:max_points]
            merged = merged[np.sort(keep_idx)]
        if len(merged) < 30:
            return False
        tree = cKDTree(merged)
        neighbors = tree.query(merged, k=min(12, len(merged)), workers=2)[1]
        support = merged[neighbors]
        support -= support.mean(axis=1, keepdims=True)
        normals = np.linalg.eigh(np.swapaxes(support, 1, 2) @ support)[1][:, :, 0]
        self.target = merged
        self.tree = tree
        self.normals = normals
        self._ray_ranges = None
        self._last_extend_xy = (cx, cy)
        return True

    def _ray_bins(self, points):
        rays = points[:, :3] - self.world_from_lidar[:3, 3]
        planar = np.hypot(rays[:, 0], rays[:, 1])
        azimuth = ((np.degrees(np.arctan2(rays[:, 1], rays[:, 0])) + 180.) / 2).astype(int) % 180
        elevation = np.clip(((np.degrees(np.arctan2(rays[:, 2], planar)) + 90.) / 2).astype(int), 0, 89)
        return azimuth, elevation, np.hypot(planar, rays[:, 2])

    def potentially_visible(self, points):
        if self.omnidirectional:
            visible = np.ones(len(points), dtype=bool)
        else:
            visible = (points[:, 0] >= -.15) & (abs(points[:, 1]) <= 1.82 * points[:, 0] + .4)
        if self._ray_ranges is not None:
            azimuth, elevation, distance = self._ray_bins(points)
            low_el, high_el = getattr(self, '_elev_bounds', (0, 89))
            visible &= (elevation >= low_el) & (elevation <= high_el)
            limit = self._ray_ranges[azimuth, elevation]
            # Farthest neighboring return is conservative at obstacle boundaries.
            # Within the sensor's vertical FOV, an empty ray still counts.
            visible &= (limit == 0) | (distance <= limit + np.maximum(.30, .035 * limit))
        elif self.tree is not None and len(points):
            near_dist, _ = self.tree.query(points[:, :3], distance_upper_bound=1.6)
            visible &= near_dist < 1.6
        return visible

    @property
    def ready(self):
        return self.tree is not None


def ground_from_odometry(metadata, require_registration_cloud=True):
    odom = metadata.get('odom') or {}
    if require_registration_cloud and not metadata.get('registration_cloud'):
        return None
    if not (odom.get('valid') and not odom.get('degenerated')):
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

    def track_pose(self, metadata):
        """Compute canonical UAV ground pose from continuous/interpolated FAST-LIO odometry without altering submap."""
        if self.canonical_from_odom is None:
            return None
        pose = ground_from_odometry(metadata, require_registration_cloud=False)
        if pose is None:
            return None
        world_from_ground, identity = pose
        if self.reset_id is not None and identity != self.reset_id:
            return None
        return self.canonical_from_odom @ world_from_ground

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
    fine_src = downsample(source, .09, 6200)[:, :3]
    matrix = np.array(initial, dtype=float, copy=True)
    eig = 0.
    if not len(fine_src):
        return Alignment(matrix, float('inf'), 0., 0.)
    coarse_src = fine_src[::max(1, len(fine_src) // 2000)]
    for iteration in range(iterations):
        active = coarse_src if iteration < 9 else fine_src
        points = transform_points(matrix, active)
        gate = .52 if iteration < 4 else (.27 if iteration < 7 else .17)
        distance, index = ref.tree.query(points, distance_upper_bound=gate)
        keep = distance < gate
        if np.count_nonzero(keep) < 30:
            break
        x, normals = points[keep], ref.normals[index[keep]]
        error = np.sum((x - ref.target[index[keep]]) * normals, axis=1)
        weights = np.sqrt(np.minimum(1., .055 / np.maximum(abs(error), 1e-8)))
        basis = np.column_stack((np.cross(x, normals), normals)) * weights[:, None]
        ata = basis.T @ basis
        atb = -basis.T @ (error * weights)
        update = np.linalg.lstsq(ata, atb, rcond=1e-5)[0]
        if not np.isfinite(update).all():
            break
        eig = float(np.linalg.eigvalsh(ata / len(x))[0])
        matrix = rigid(Rotation.from_rotvec(update[:3]).as_matrix(), update[3:]) @ matrix
        if iteration >= 9 and np.linalg.norm(update) < .0003:
            break
    points = transform_points(matrix, fine_src)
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
    if max(shape) > 520:
        raise ValueError('配准点云超出室内体素搜索范围')
    image = np.zeros((7, *shape), np.float32)
    image[cell[:, 2], xy[:, 0], xy[:, 1]] = 1
    return image, start


class GravityConstrainedBBS3D:
    """Yaw sweep with single-target FFT correlations and vectorized branch-and-bound."""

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
        src_xy = np.ascontiguousarray(src[:, :2], dtype=np.float32)
        src_z_bin = np.clip(np.floor(src[:, 2] / .55).astype(np.int32), 0, 6)
        max_r = float(np.hypot(src_xy[:, 0], src_xy[:, 1]).max())
        max_cloud_span = int(math.ceil(2.0 * max_r / coarse)) + 3
        ht, wt = target.shape[1], target.shape[2]
        fft_h = 1 << int(math.ceil(math.log2(max(8, ht + max_cloud_span))))
        fft_w = 1 << int(math.ceil(math.log2(max(8, wt + max_cloud_span))))
        target_fft = np.fft.rfft2(target, s=(fft_h, fft_w), axes=(1, 2))

        coarse_pool = []
        low_bound = np.ceil(self.bounds[:, 0] / coarse).astype(int)
        high_bound = np.floor(self.bounds[:, 1] / coarse).astype(int)
        for yaw in range(-180, 180, self.angle_step):
            rad = math.radians(yaw)
            c, s = math.cos(rad), math.sin(rad)
            rx = c * src_xy[:, 0] - s * src_xy[:, 1]
            ry = s * src_xy[:, 0] + c * src_xy[:, 1]
            cx = np.floor(rx / coarse).astype(np.int32)
            cy = np.floor(ry / coarse).astype(np.int32)
            sx0, sy0 = int(cx.min()), int(cy.min())
            hc = int(cx.max()) - sx0 + 1
            wc = int(cy.max()) - sy0 + 1
            if max(hc, wc) > 520:
                raise ValueError('配准点云超出室内体素搜索范围')
            if ht + hc - 1 > fft_h or wt + wc - 1 > fft_w:
                fft_h = 1 << int(math.ceil(math.log2(ht + hc)))
                fft_w = 1 << int(math.ceil(math.log2(wt + wc)))
                target_fft = np.fft.rfft2(target, s=(fft_h, fft_w), axes=(1, 2))
            cloud_rev = np.zeros((7, hc, wc), np.float32)
            cloud_rev[src_z_bin, (hc - 1) - (cx - sx0), (wc - 1) - (cy - sy0)] = 1.0
            cloud_fft = np.fft.rfft2(cloud_rev, s=(fft_h, fft_w), axes=(1, 2))
            scores = np.fft.irfft2((target_fft * cloud_fft).sum(axis=0), s=(fft_h, fft_w))[:ht + hc - 1, :wt + wc - 1]
            shifts = origin - np.array((sx0, sy0)) - np.array((hc, wc)) + 1
            low = np.maximum(0, low_bound - shifts)
            high = np.minimum(scores.shape, high_bound - shifts + 1)
            if high[0] <= low[0] or high[1] <= low[1]:
                continue
            area = scores[low[0]:high[0], low[1]:high[1]]
            k_top = min(4, area.size)
            top = np.argpartition(area.ravel(), -k_top)[-k_top:]
            for row, col in zip(*np.unravel_index(top, area.shape)):
                xy = coarse * (np.array([row, col]) + low + shifts)
                coarse_pool.append((float(area[row, col]), xy[0], xy[1], float(yaw)))

        seeds = self._diverse(coarse_pool, max(15, self.candidates * 4), .48, 8)
        offsets_9 = np.array([(dx, dy) for dx in (-1, 0, 1) for dy in (-1, 0, 1)], dtype=np.int32)
        for step, step_yaw in ((.20, 2.5), (.10, 1.25)):
            occupancy, origin = grid(tgt, step)
            occupied = occupancy.astype(bool)
            occ_h, occ_w = occupied.shape[1], occupied.shape[2]
            upper = ndimage.maximum_filter(occupied, size=(1, 3, 3), mode='constant')
            rot_cache = {}
            children = []
            keep_limit = max(10, 2 * self.candidates)
            prune_floor = 0
            for _, x, y, yaw in seeds:
                for new_yaw in (yaw - step_yaw, yaw, yaw + step_yaw):
                    coords = rot_cache.get(new_yaw)
                    if coords is None:
                        rad = math.radians(new_yaw)
                        c, s = math.cos(rad), math.sin(rad)
                        coords = np.column_stack((c * src_xy[:, 0] - s * src_xy[:, 1],
                                                  s * src_xy[:, 0] + c * src_xy[:, 1]))
                        rot_cache[new_yaw] = coords
                    base_xy = np.floor((coords + [x, y]) / step).astype(np.int32) - origin
                    in_center = ((base_xy[:, 0] >= 0) & (base_xy[:, 0] < occ_h)
                                 & (base_xy[:, 1] >= 0) & (base_xy[:, 1] < occ_w))
                    upper_bound = int(np.count_nonzero(upper[src_z_bin[in_center], base_xy[in_center, 0], base_xy[in_center, 1]]))
                    if upper_bound == 0 or (len(children) >= keep_limit and upper_bound <= prune_floor):
                        continue
                    shifted = base_xy[None, :, :] + offsets_9[:, None, :]
                    valid = ((shifted[:, :, 0] >= 0) & (shifted[:, :, 0] < occ_h)
                             & (shifted[:, :, 1] >= 0) & (shifted[:, :, 1] < occ_w))
                    sx = np.clip(shifted[:, :, 0], 0, occ_h - 1)
                    sy = np.clip(shifted[:, :, 1], 0, occ_w - 1)
                    hits = occupied[src_z_bin[None, :], sx, sy] & valid
                    counts = np.count_nonzero(hits, axis=1)
                    for idx_off, score in enumerate(counts.tolist()):
                        if score > 0:
                            ox, oy = offsets_9[idx_off]
                            children.append((score, x + ox * step, y + oy * step, new_yaw))
                    if len(children) >= keep_limit * 4:
                        prune_floor = sorted((c[0] for c in children), reverse=True)[keep_limit - 1]
            seeds = self._diverse(children, keep_limit, step * 1.6, step_yaw * 1.4)
        seeds = self._diverse(seeds, self.candidates, .45, 8.)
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
    """Anchor-and-Hold registration: single initial alignment + independent LIO dead-reckoning + opportunistic refinement."""

    def __init__(self, reference=None, stationary=False, matcher=None):
        from concurrent.futures import ThreadPoolExecutor

        self.reference = reference or VehicleStaticReference()
        self.submap = UavSubmapBuilder(stationary=stationary)
        self.matcher = matcher or GravityConstrainedBBS3D()
        self.executor = ThreadPoolExecutor(max_workers=1, thread_name_prefix='AirGround alignment')
        self.state = 'WAITING'
        self.alignment = None
        self.anchored = False
        self.anchor_frozen = False
        self.opportunistic_updates = 0
        self.latest_pose = None
        self.last_valid = None
        self.last_start = -math.inf
        self.last_search_pose = None
        self.manual = None
        self.force_manual = False
        self.generation = 0
        self.future = None
        self.search_attempts = 0

    @property
    def is_aligned(self):
        return self.state in ('LOCKED', 'ANCHORED') and self.alignment is not None

    def set_anchor_frozen(self, frozen):
        self.anchor_frozen = bool(frozen)
        if self.anchor_frozen and self.is_aligned:
            self.state = 'ANCHORED'

    def reseed(self, initial=None, *, force=False):
        self.generation += 1
        self.alignment = None
        self.anchored = False
        self.anchor_frozen = False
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
        if pose is None and self.anchored:
            pose = self.submap.track_pose(frame.metadata)
        if incoming is None and previous is not None and self.submap.reset_id != previous:
            self.latest_pose = None
            self.reseed()
        if pose is not None:
            self.latest_pose = pose
            self.last_valid = now
        self.tick(now)
        if pose is not None and self.is_aligned:
            return self.alignment.matrix @ pose
        return None

    def _accept_opportunistic(self, candidate):
        if candidate is None or self.alignment is None:
            return False
        if (candidate.inlier_ratio < .45 or candidate.residual_m >= .10
                or candidate.minimum_eigenvalue < 2e-5):
            return False
        delta = inverse(self.alignment.matrix) @ candidate.matrix
        shift_m = float(np.linalg.norm(delta[:3, 3]))
        rot_deg = float(np.rad2deg(Rotation.from_matrix(delta[:3, :3]).magnitude()))
        return shift_m <= 1.25 and rot_deg <= 12.0

    def tick(self, now):
        if self.last_valid is not None and now - self.last_valid > .65:
            if self.anchored and self.alignment is not None:
                # Anchor-and-Hold: keep anchored world transform across transient packet drops / non-overlapping flight
                if self.state == 'LOCKED':
                    self.state = 'ANCHORED'
            elif self.state != 'DEGRADED':
                self.reseed(self.manual, force=self.force_manual)
                self.state = 'DEGRADED'
        if self.future is not None and self.future[1].done():
            generation, job = self.future
            self.future = None
            if generation == self.generation:
                result = job.result()
                self.manual = None
                if result is None:
                    if self.anchored and self.alignment is not None:
                        # Separated / non-overlapping FOV or temporary occlusion: hold anchor via FAST-LIO dead-reckoning
                        self.state = 'ANCHORED'
                    else:
                        self.reseed()
                        self.last_start = now
                        self.state = 'RELOCALIZING'
                else:
                    if self.anchored and self.alignment is not None:
                        if self._accept_opportunistic(result):
                            self.alignment = replace(
                                result,
                                matrix=smooth_se3(self.alignment.matrix, result.matrix, amount=.25),
                            )
                            self.opportunistic_updates += 1
                            self.state = 'ANCHORED' if self.anchor_frozen else 'LOCKED'
                        else:
                            self.state = 'ANCHORED'
                    else:
                        self.alignment = result
                        self.anchored = True
                        self.state = 'ANCHORED' if self.anchor_frozen else 'LOCKED'
        if (not self.reference.ready or self.latest_pose is None or self.last_valid is None
                or now - self.last_valid > .65):
            return
        if self.force_manual:
            self.alignment = Alignment(self.manual, math.inf, 0., 0., 'forced')
            self.anchored = True
            self.anchor_frozen = True
            self.manual, self.force_manual = None, False
            self.state = 'ANCHORED'
            return
        if self.future is not None or self.anchor_frozen or (self.alignment is not None and self.alignment.mode == 'forced'):
            return
        interval = now - self.last_start
        move_gate = .80 if self.state == 'ANCHORED' else .20
        rot_gate = 10.0 if self.state == 'ANCHORED' else 4.0
        min_wait = 1.10 if self.state == 'ANCHORED' else .20
        idle_wait = 1.80 if self.state == 'ANCHORED' else .42
        moved = self.last_search_pose is None or (
            np.linalg.norm(self.latest_pose[:3, 3] - self.last_search_pose[:3, 3]) > move_gate or
            Rotation.from_matrix(self.latest_pose[:3, :3] @ self.last_search_pose[:3, :3].T).magnitude()
            > np.deg2rad(rot_gate))
        if interval < min_wait or (interval < idle_wait and not moved):
            return
        min_frames = 2 if self.search_attempts == 0 else 3
        if len(self.submap.frames) < min_frames and self.manual is None:
            return
        initial = self.alignment.matrix if self.alignment else self.manual
        guided = self.manual is not None or (self.alignment is not None and self.alignment.mode == 'guided')
        self.last_search_pose = self.latest_pose
        self.last_start = now
        if self.alignment is None:
            self.state = 'SEARCHING'
            self.search_attempts += 1
        source = self.submap.points()
        options = {'guided': True} if guided else {}
        self.future = (self.generation, self.executor.submit(self.matcher.align, self.reference, source, initial,
                                                            **options))

    def world_from_ground(self):
        if self.is_aligned and self.latest_pose is not None:
            return self.alignment.matrix @ self.latest_pose
        return None

    def close(self):
        try:
            self.executor.shutdown(wait=True, cancel_futures=True)
        except TypeError:
            self.executor.shutdown(wait=True)
