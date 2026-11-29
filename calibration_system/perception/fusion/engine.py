"""Conservative geometric association. Unknown/ambiguous is always null."""
from dataclasses import dataclass
import math

import numpy as np

from ..calibration.session import rigid
from .projection import project_pixels


@dataclass
class CloudFrame:
    xyz: np.ndarray
    lidar_id: str
    serial: str
    frame_id: str
    timestamp: float
    clock_domain: str
    full_resolution: bool = False
    unit: str = "m"
    # Unit up vector expressed in this cloud's frame; caller must establish it.
    up_vector: tuple | None = None
    # Optional surveyed plane ax+by+cz+d=0, normal of unit length, metres.
    ground_plane: tuple | None = None
    timestamp_uncertainty_s: float = 0.0
    source: str = "unspecified"
    # Diagnostics only: never compare these with a monotonic image timestamp.
    ros_header_timestamp: float | None = None
    received_unix: float | None = None
    # Optional measured per-return intensity. Never used by XYZ ranging.
    # Keep appended for positional compatibility with existing CloudFrame users.
    intensity: np.ndarray | None = None
    intensity_convention: str | None = None


def project_cloud(xyz, camera, transform):
    """Project EVERY finite, forward point, with raw-image lens distortion.

    Return (pixels Nx2, camera_points Nx3, original_indices N). No preview,
    voxel filtering, stride, cap, or bounding-box sampling is used.
    """
    xyz = np.asarray(xyz, dtype=float)
    if xyz.ndim != 2 or xyz.shape[1] != 3:
        raise ValueError("cloud_shape_invalid")
    t = rigid(transform)
    indices = np.flatnonzero(np.isfinite(xyz).all(axis=1))
    points = xyz[indices] @ t[:3, :3].T + t[:3, 3]
    front = points[:, 2] > 0.05
    points, indices = points[front], indices[front]
    if not len(points):
        return np.empty((0, 2)), points, indices
    uv = project_pixels(points, camera.K, camera.D)
    visible = (np.isfinite(uv).all(axis=1) & (uv[:, 0] >= 0) & (uv[:, 0] < camera.width)
               & (uv[:, 1] >= 0) & (uv[:, 1] < camera.height))
    return uv[visible], points[visible], indices[visible]


def _inside(uv, box):
    return ((uv[:, 0] >= box[0]) & (uv[:, 0] <= box[2])
            & (uv[:, 1] >= box[1]) & (uv[:, 1] <= box[3]))


@dataclass
class _GroupStatistics:
    depth: float
    spread: float
    position: np.ndarray | None
    normal: np.ndarray | None
    plane_rms: float | None


def _group_statistics(group, points):
    """One evaluation per unchanged point set, using the original arithmetic."""
    patch = points[group]
    depth = float(np.median(patch[:, 2]))
    spread = float(np.quantile(patch[:, 2], .9) - np.quantile(patch[:, 2], .1))
    position, normal, plane_rms = None, None, None
    if len(group) >= 3:
        position = np.median(patch, axis=0)
        _, singular, directions = np.linalg.svd(patch - position, full_matrices=False)
        normal = directions[-1]
        plane_rms = float(singular[-1] / math.sqrt(len(group)))
    return _GroupStatistics(depth, spread, position, normal, plane_rms)


def _depth_groups(ids, points):
    """Split at depth gaps, then bound total span (single links cannot grow it).

    The span bound is the existing spread gate, applied to the full range.
    Recursive largest-gap cuts are deterministic and preserve every return;
    they propose hypotheses, never establish object identity by themselves.
    """
    ids = ids[np.argsort(points[ids, 2])]
    if not len(ids):
        return []
    z = points[ids, 2]
    cuts = np.flatnonzero(np.diff(z) > np.maximum(.35, .025 * z[:-1])) + 1
    pending = list(np.split(ids, cuts))
    groups = []
    while pending:
        group = pending.pop()
        depths = points[group, 2]
        # Use the nearest depth so spatial subsets retain the same bound.
        if depths[-1] - depths[0] <= max(.6, .08 * depths[0]):
            groups.append(group)
        else:
            gaps = np.diff(depths)
            cuts = np.flatnonzero(np.isclose(gaps, gaps.max(), rtol=1e-7, atol=1e-12))
            # Equal-sized bridge gaps: prefer the edge of a dense mode. For
            # uniform surfaces use a balanced cut, avoiding one-point peeling.
            adjacent = np.minimum(np.r_[np.inf, gaps[:-1]], np.r_[gaps[1:], np.inf])
            cuts = cuts[np.isclose(adjacent[cuts], adjacent[cuts].min(), rtol=1e-7, atol=1e-12)]
            cut = int(cuts[np.argmin(np.abs(cuts - (len(group) - 2) / 2))]) + 1
            pending.extend((group[:cut], group[cut:]))
    return sorted(groups, key=lambda g: points[g[0], 2])


def _spatial_groups(ids, uv, box):
    """Exact connected components in box-normalized UV, L-infinity radius .35.

    Cells are an adjacency index, NOT downsampling: all points in a cell are
    mutually adjacent. Neighbor cells join only if a real point pair connects
    them. This avoids an NxN graph for dense full-resolution patches.
    """
    from scipy.spatial import cKDTree

    normalized = (uv[ids] - box[:2]) / (box[2:] - box[:2])
    keys, inverse = np.unique(np.floor(normalized / .35).astype(int), axis=0, return_inverse=True)
    members = [np.flatnonzero(inverse == i) for i in range(len(keys))]
    lookup = {tuple(k): i for i, k in enumerate(keys)}
    trees = [cKDTree(normalized[m]) for m in members]
    neighbors = [set() for _ in keys]
    for i, (x, y) in enumerate(keys):
        for dx, dy in ((0, 1), (1, -1), (1, 0), (1, 1)):
            j = lookup.get((x + dx, y + dy))
            if j is None:
                continue
            distance, _ = trees[i].query(normalized[members[j]], p=np.inf)
            if np.any(distance <= .35):
                neighbors[i].add(j)
                neighbors[j].add(i)
    unseen, groups = set(range(len(keys))), []
    while unseen:
        pending, cells = [min(unseen)], []
        while pending:
            i = pending.pop()
            if i not in unseen:
                continue
            unseen.remove(i)
            cells.append(i)
            pending.extend(neighbors[i] & unseen)
        # Keep the incoming depth order, also used by paired display previews.
        groups.append(ids[np.sort(np.concatenate([members[i] for i in cells]))])
    return groups


def _ground_mask(xyz, cloud):
    """Remove a supplied plane or a broad, level low-height mode.

    Estimate from the full cloud using height bins and robust plane fitting;
    never assume the optical y axis or LiDAR z axis is gravity.
    """
    finite = np.isfinite(xyz).all(axis=1)
    mask = np.zeros(len(xyz), bool)
    if cloud.ground_plane is not None:
        plane = np.asarray(cloud.ground_plane, float)
        if plane.shape != (4,) or not np.isfinite(plane).all() or not np.isclose(np.linalg.norm(plane[:3]), 1, atol=1e-4):
            raise ValueError("ground_plane_invalid")
        mask[finite] = np.abs(xyz[finite] @ plane[:3] + plane[3]) <= 0.12
        return mask
    if cloud.up_vector is None:
        raise ValueError("ground_reference_missing")
    up = np.asarray(cloud.up_vector, float)
    if up.shape != (3,) or not np.isfinite(up).all() or not np.isclose(np.linalg.norm(up), 1, atol=1e-4):
        raise ValueError("up_vector_invalid")
    points = xyz[finite]
    if len(points) < 12:
        return mask
    height = points @ up
    bins = np.floor(height / 0.15).astype(np.int64)
    # The usual scan spans a few hundred height bins. Counting that bounded
    # integer range avoids sorting every point, with identical keys/counts.
    # Pathological coordinates retain the original sparse implementation.
    low, high = int(bins.min()), int(bins.max())
    if high - low <= 100_000:
        histogram = np.bincount(bins - low)
        occupied = np.flatnonzero(histogram)
        keys, counts = occupied + low, histogram[occupied]
    else:
        keys, counts = np.unique(bins, return_counts=True)
    # Consider low height modes only. A roof/table must not become the floor.
    low_limit = np.quantile(height, 0.35)
    for key in keys[np.argsort(counts)[::-1][:8]]:
        selected = np.abs(height - (key + .5) * .15) <= .15
        sample = points[selected]
        if len(sample) < 12 or np.median(sample @ up) > low_limit:
            continue
        center = np.median(sample, axis=0)
        _, values, vt = np.linalg.svd(sample - center, full_matrices=False)
        normal = vt[-1]
        if abs(normal @ up) < .97 or values[1] / math.sqrt(len(sample)) < .4:
            continue
        # Require a planar patch, not a roughly horizontal slice of an object.
        if np.quantile(np.abs((sample - center) @ normal), .9) > .07:
            continue
        mask[finite] = np.abs((points - center) @ normal) <= .12
        break
    return mask


class FusionEngine:
    def __init__(self, calibration, max_time_delta_s=0.10, *, min_points=6,
                 temporal_association=False):
        if not np.isfinite(max_time_delta_s) or max_time_delta_s <= 0 or min_points < 3:
            raise ValueError("invalid_fusion_configuration")
        self.calibration = calibration
        self.max_time_delta_s = float(max_time_delta_s)
        self.min_points = int(min_points)
        self.temporal_association = bool(temporal_association)
        self._range_priors = {}

    def fuse(self, request, detections, clouds=()):
        """Return copies of detections with contract V1 distance fields.

        Live request clock_domain=host_monotonic uses received_monotonic.
        Explicit offline domains use timestamp (never captured_at guessed into
        another clock). A nearest full frame per LiDAR is selected, without
        accumulating moving scans. Call from a worker, not the GUI event loop.
        """
        outputs = [dict(d, distance_m=None, position_m=None, lidar_id=None,
                        distance_quality={"status": "rejected", "reason": "no_cloud"}) for d in detections]
        camera_name = request.get("camera")
        camera = self.calibration.cameras.get(camera_name)

        def reject_all(reason, **extra):
            self._forget_camera(camera_name)
            for out in outputs:
                out["distance_quality"] = {"status": "rejected", "reason": reason, **extra}
            return outputs

        if not self.calibration.is_current():
            return reject_all("calibration_session_changed")
        if camera is None:
            return reject_all("unknown_camera")
        if request.get("serial") != camera.serial:
            return reject_all("camera_serial_mismatch")
        if (request.get("width"), request.get("height")) != (camera.width, camera.height):
            return reject_all("image_size_mismatch")
        # Contract V1 frame_id identifies an image, not a TF frame. Optional
        # optical_frame names the physical coordinate system explicitly.
        if request.get("optical_frame", camera.frame_id) != camera.frame_id:
            return reject_all("camera_frame_mismatch")
        if (request.get("orientation", "raw") != camera.orientation
                or request.get("rectified", False) or request.get("rotation_deg", 0) != 0
                or request.get("flip_x", False) or request.get("flip_y", False)):
            return reject_all("image_orientation_mismatch")
        # Image/intrinsic QA applies before sensor selection. A validated
        # direct camera-LiDAR pair is independent of the surround pose graph;
        # measurement_errors below still authorizes EACH selected pair.
        errors = self.calibration.image_errors(camera_name)
        if errors:
            return reject_all("calibration_invalid", details=errors)
        domain = request.get("clock_domain")
        try:
            timestamp = float(request["received_monotonic"] if domain == "host_monotonic" else request["timestamp"])
            if not domain or not np.isfinite(timestamp):
                raise ValueError()
        except (KeyError, ValueError, TypeError):
            return reject_all("image_timestamp_invalid")
        nearest, rejected = {}, []
        for cloud in clouds:
            profile = self.calibration.lidars.get(cloud.lidar_id)
            reason = None
            if not profile:
                reason = "unknown_lidar"
            elif cloud.serial != profile.get("serial"):
                reason = "lidar_serial_mismatch"
            elif cloud.frame_id != profile.get("frame"):
                reason = "lidar_frame_mismatch"
            elif cloud.unit != "m":
                reason = "cloud_unit_mismatch"
            elif cloud.full_resolution is not True:
                reason = "sampled_cloud_forbidden"
            elif self.calibration.measurement_errors(camera_name, cloud.lidar_id):
                reason = "calibration_invalid"
            elif cloud.clock_domain != domain:
                reason = "clock_domain_mismatch"
            elif (not isinstance(cloud.timestamp, (int, float, np.number))
                  or not isinstance(cloud.timestamp_uncertainty_s, (int, float, np.number))
                  or not np.isfinite(cloud.timestamp) or not np.isfinite(cloud.timestamp_uncertainty_s)
                  or cloud.timestamp_uncertainty_s < 0):
                reason = "cloud_timestamp_invalid"
            else:
                delta = abs(timestamp - cloud.timestamp)
                if delta + cloud.timestamp_uncertainty_s > self.max_time_delta_s:
                    reason = "time_delta_exceeded"
            if reason:
                rejected.append({"lidar_id": cloud.lidar_id, "reason": reason,
                                 "details": self.calibration.measurement_errors(camera_name, cloud.lidar_id)})
                continue
            if cloud.lidar_id not in nearest or delta < nearest[cloud.lidar_id][0]:
                nearest[cloud.lidar_id] = (delta, cloud)
        if not nearest:
            return reject_all(rejected[0]["reason"] if rejected else "no_cloud", sources=rejected)
        boxes = []
        for d in detections:
            try:
                b = np.asarray(d["bbox_xyxy"], float)
                valid = b.shape == (4,) and np.isfinite(b).all() and 0 <= b[0] < b[2] <= camera.width and 0 <= b[1] < b[3] <= camera.height
                boxes.append(b if valid else None)
            except (ValueError, TypeError, KeyError):
                boxes.append(None)
        candidates = [[] for _ in outputs]
        failures = [[] for _ in outputs]
        for lidar_id, (delta, cloud) in nearest.items():
            try:
                xyz = np.asarray(cloud.xyz, float)
                transform = self.calibration.transform(camera_name, lidar_id)
                uv, points, indices = project_cloud(xyz, camera, transform)
                ground = _ground_mask(xyz, cloud)[indices]
                up = cloud.up_vector if cloud.up_vector is not None else cloud.ground_plane[:3]
                camera_up = transform[:3, :3] @ np.asarray(up, float)
                hints = self._current_hints(request, detections, boxes, lidar_id, timestamp)
                results = self._associate_many(uv, points, ground, boxes, camera_up,
                                               depth_hints=hints)
                for i, result in enumerate(results):
                    result.update(lidar_id=lidar_id, time_delta_s=delta,
                                  calibration_scope=self.calibration.measurement_scope(camera_name, lidar_id),
                                  clock_domain=domain, input_points=len(xyz), projected_points=len(points),
                                  position_frame=camera.frame_id, session_id=self.calibration.session_id,
                                  calibration_warnings=self.calibration.warnings,
                                  timestamp_uncertainty_s=cloud.timestamp_uncertainty_s,
                                  source=cloud.source)
                    (candidates[i] if result["reason"] == "accepted" else failures[i]).append(result)
            except (ValueError, TypeError) as exc:
                for failure in failures:
                    failure.append({"reason": str(exc), "lidar_id": lidar_id})
        for i, out in enumerate(outputs):
            valid = candidates[i]
            if not valid:
                out["distance_quality"] = {"status": "rejected", "reason": failures[i][0]["reason"] if failures[i] else "no_points", "sources": failures[i] + rejected}
                continue
            positions = np.array([r["position"] for r in valid])
            if len(valid) > 1 and np.max(np.linalg.norm(positions - positions[0], axis=1)) > .5:
                # A rejected association must not look like a selected target in
                # the detail dialog, including previews nested in source QA.
                sources = [{k: v for k, v in r.items() if k not in
                            ("preview_points_camera_m", "preview_pixels")} for r in valid]
                out["distance_quality"] = {"status": "rejected", "reason": "lidar_disagreement", "sources": sources}
                continue
            # Keep a single real sensor estimate, never blend unaligned returns.
            best = min(valid, key=lambda r: (r["depth_spread_m"], r["time_delta_s"]))
            position = best.pop("position")
            out.update(distance_m=float(np.linalg.norm(position)), position_m=position,
                       lidar_id=best["lidar_id"], distance_quality={"status": "accepted", **best})
        self._remember_ranges(request, outputs, boxes, timestamp)
        return outputs

    def _forget_camera(self, camera):
        self._range_priors = {k: v for k, v in self._range_priors.items() if k[0] != camera}

    @staticmethod
    def _bbox_overlap(a, b):
        overlap = np.maximum(0., np.minimum(a[2:], b[2:]) - np.maximum(a[:2], b[:2])).prod()
        union = np.prod(a[2:] - a[:2]) + np.prod(b[2:] - b[:2]) - overlap
        return float(overlap / union) if union > 0 else 0.

    def _prior_key(self, request, detection, lidar):
        track = detection.get("track_id")
        if not self.temporal_association or type(track) is not int or track < 0:
            return None
        generation = request.get("generation")
        if not isinstance(generation, str) or not generation:
            return None
        return (request.get("camera"), request.get("serial"), generation,
                request.get("clock_domain"), lidar, track, detection.get("class_id"))

    def _current_hints(self, request, detections, boxes, lidar, timestamp):
        # A hint never supplies a distance. It can distinguish CURRENT supported
        # clusters for the same recently observed object, within tight bounds.
        self._range_priors = {k: v for k, v in self._range_priors.items()
                              if timestamp - v["independent_timestamp"] <= .6}
        ids = [d.get("track_id") for d in detections]
        hints = []
        for d, box in zip(detections, boxes):
            key = self._prior_key(request, d, lidar)
            prior = self._range_priors.get(key)
            if (prior is None or box is None or ids.count(d.get("track_id")) != 1
                    or not 0 < timestamp - prior["timestamp"] <= .6
                    or not 0 <= timestamp - prior["independent_timestamp"] <= .6
                    or self._bbox_overlap(box, prior["bbox"]) < .5):
                hints.append(None)
            else:
                hints.append(dict(prior, age_s=timestamp - prior["timestamp"]))
        return hints

    def _remember_ranges(self, request, detections, boxes, timestamp):
        if not self.temporal_association:
            return
        ids = [d.get("track_id") for d in detections]
        for d, box in zip(detections, boxes):
            if d.get("distance_m") is None or box is None or ids.count(d.get("track_id")) != 1:
                continue
            key = self._prior_key(request, d, d.get("lidar_id"))
            if key is not None:
                # An ambiguous frame must not renew its own authority forever.
                # Reacquire an independent single-surface observation by .6s.
                previous = self._range_priors.get(key)
                guided = d.get("distance_quality", {}).get("temporal_association")
                independent = (previous["independent_timestamp"]
                               if guided and previous is not None else timestamp)
                self._range_priors[key] = dict(timestamp=timestamp, bbox=np.array(box, copy=True),
                    independent_timestamp=independent,
                    position=np.asarray(d["position_m"], float), request_id=request.get("request_id"))
        # Bound lifetime and storage even with a stream of new tracker IDs.
        self._range_priors = dict(sorted(self._range_priors.items(),
                                        key=lambda item: item[1]["timestamp"])[-300:])

    def _associate(self, uv, points, ground, box, other_boxes, camera_up):
        """Compatibility entry: perform the same joint competition as fuse()."""
        return self._associate_many(uv, points, ground, [box, *other_boxes], camera_up)[0]

    def _box_candidates(self, uv, points, ground, box, others, camera_up, *, inside=None):
        if inside is None:
            inside = _inside(uv, box)
        available = inside & ~ground
        width, height = box[2:] - box[:2]
        central_box = box + np.array([.2 * width, .2 * height, -.2 * width, -.2 * height])
        center = _inside(uv, central_box)
        outer = box + np.array([-.2 * width, -.2 * height, .2 * width, .2 * height])
        ring = _inside(uv, outer) & ~inside & ~ground
        # Other detections are unknown foreground, not negative wall evidence.
        # They may compete for support below; they cannot extend our surface.
        clean_ring = ring & ~others
        # Index the complete ring once. Subsetting preserves global point order
        # and exactly the same depth predicate, without a full scan per group.
        clean_ring_ids = np.flatnonzero(clean_ring)
        ring_depths = points[clean_ring_ids, 2]
        groups = [g for depth in _depth_groups(np.flatnonzero(available), points)
                  for g in _spatial_groups(depth, uv, box)]
        base = {"box_points": int(inside.sum()), "ground_points": int((inside & ground).sum()),
                "association_method": "bounded_depth_uv_competition_v1",
                "ring_other_detection_points": int((ring & others).sum()),
                "clusters": len(groups), "cluster_evidence": []}
        plausible, foreground, background_count, ground_like = [], [], 0, 0
        for group in groups:
            stats = _group_statistics(group, points)
            z, spread = stats.depth, stats.spread
            central = int(center[group].sum())
            row = dict(points=len(group), central_points=central,
                       exclusive_points=int((~others[group]).sum()), depth_m=z,
                       depth_range_m=[float(points[group, 2].min()), float(points[group, 2].max())],
                       depth_spread_m=spread, ring_points=0)
            base["cluster_evidence"].append(row)
            reason = self._support_reason(group, uv, points, center, box, camera_up, stats=stats)
            if len(group) >= 3:
                foreground.append((group, z))
            if reason == "ground_like_surface":
                ground_like += len(group)
            # Surface extension needs fixed depth agreement, spatial adjacency
            # and a common fitted plane, not a mixed cluster's depth spread.
            if len(group) >= 3:
                from scipy.spatial import cKDTree

                row["plane_rms_m"] = stats.plane_rms
                row["normal_dot_up"] = float(abs(stats.normal @ camera_up))
                ring_ids = clean_ring_ids[np.abs(ring_depths - z) <= max(.25, .025 * z)]
                if len(ring_ids) and row["plane_rms_m"] < .08:
                    residual = np.abs((points[ring_ids] - stats.position) @ stats.normal)
                    distance, _ = cKDTree(uv[group] / [width, height]).query(uv[ring_ids] / [width, height], p=np.inf)
                    row["ring_points"] = int(((residual <= .12) & (distance <= .35)).sum())
                if row["ring_points"] >= max(4, .25 * len(group)):
                    background_count += len(group)
                    reason = "background_or_wall"
            row["reason"] = reason
            if reason == "supported":
                plausible.append((group, stats, row))
        base["background_points"] = background_count
        if available.sum() < self.min_points:
            failure = "ground_only" if (inside & ground).any() else "no_points"
        elif background_count:
            failure = "background_or_wall"
        elif ground_like:
            failure = "ground_like_surface"
        else:
            failure = "insufficient_object_support"
        return base, plausible, foreground, center, failure

    def _support_reason(self, group, uv, points, center, box, camera_up, *, stats=None):
        if len(group) < self.min_points or center[group].sum() < max(3, .3 * len(group)):
            return "insufficient_object_support"
        if np.any(np.ptp(uv[group], axis=0) < .12 * (box[2:] - box[:2])):
            return "insufficient_spatial_extent"
        normalized = (uv[group] - np.median(uv[group], axis=0)) / (box[2:] - box[:2])
        if np.linalg.matrix_rank(normalized, tol=1e-6) < 2:
            return "insufficient_spatial_extent"
        if stats is None:
            stats = _group_statistics(group, points)
        if stats.spread > max(.6, .08 * stats.depth):
            return "excessive_depth_spread"
        if abs(stats.normal @ camera_up) > .85 and stats.plane_rms < .08:
            return "ground_like_surface"
        return "supported"

    def _associate_many(self, uv, points, ground, boxes, camera_up, *, depth_hints=None):
        """Seed on exclusive measured support; shared points need a unique depth.

        No detection-order tie break, temporal extrapolation or nearest-point
        fallback. An optional recent track hint only selects between currently
        supported, independently owned surfaces. Shared ownership stays strict.
        """
        masks = [np.zeros(len(points), bool) if b is None else _inside(uv, b) for b in boxes]
        coverage = np.sum(masks, axis=0) if masks else np.zeros(len(points), int)
        evidence = [None if b is None else self._box_candidates(
            uv, points, ground, b, coverage > masks[i].astype(int), camera_up, inside=masks[i])
            for i, b in enumerate(boxes)]
        matches = np.zeros(len(points), int)
        owner = np.full(len(points), -1, int)
        for i, item in enumerate(evidence):
            if item is None:
                continue
            owner[masks[i] & (coverage == 1) & ~ground] = i
            # Claims can only affect shared, non-ground points in this box.
            # Keep those exact IDs once rather than scanning the full cloud
            # for every seed. No candidate or support point is sampled out.
            shared_ids = np.flatnonzero(masks[i] & (coverage > 1) & ~ground)
            shared_depths = points[shared_ids, 2]
            claim = np.zeros(len(shared_ids), bool)
            for group, stats, row in item[1]:
                exclusive = group[coverage[group] == 1]
                row["seed_points"] = len(exclusive)
                if len(exclusive) < 3:
                    continue
                seed_depth = stats.depth if len(exclusive) == len(group) else float(np.median(points[exclusive, 2]))
                row["seed_depth_m"] = seed_depth
                claim |= np.abs(shared_depths - seed_depth) <= max(.35, .025 * seed_depth)
            claimed_ids = shared_ids[claim]
            matches[claimed_ids] += 1
            owner[claimed_ids] = i
        owner[(coverage > 1) & (matches != 1)] = -1
        return [dict(reason="bbox_invalid") if item is None else self._select_candidate(
            uv, points, boxes[i], camera_up, item, owner, i,
            depth_hint=depth_hints[i] if depth_hints else None)
            for i, item in enumerate(evidence)]

    def _select_candidate(self, uv, points, box, camera_up, evidence, owner, index, *, depth_hint=None):
        base, candidates, foreground, center, failure = evidence
        plausible, unresolved = [], False
        for group, stats, row in candidates:
            unknown = int((owner[group] < 0).sum())
            row["unresolved_points"] = unknown
            row["other_owned_points"] = int(((owner[group] >= 0) & (owner[group] != index)).sum())
            selected = group[owner[group] == index]
            row["owned_points"] = len(selected)
            if unknown >= max(3, .25 * len(group)):
                row["reason"] = "overlapping_detection_ambiguity"
                unresolved = True
                continue
            if len(selected) == len(group):
                # This candidate already passed support QA with this exact
                # ordered point set. Only a changed ownership set needs a refit.
                selected_stats, reason = stats, "supported"
            else:
                selected_stats = _group_statistics(selected, points) if len(selected) >= self.min_points else None
                reason = self._support_reason(selected, uv, points, center, box, camera_up, stats=selected_stats)
            row["reason"] = reason
            if reason == "supported":
                plausible.append((selected, selected_stats))
        if not plausible:
            reason = "overlapping_detection_ambiguity" if unresolved else (
                "insufficient_object_support" if candidates else failure)
            return dict(base, reason=reason)
        if unresolved:
            return dict(base, reason="overlapping_detection_ambiguity")
        if len(plausible) > 1:
            matching = []
            if depth_hint is not None:
                previous = depth_hint["position"]
                matching = [(g, s) for g, s in plausible
                            if abs(s.depth - previous[2]) <= .15
                            and np.linalg.norm(s.position - previous) <= .25]
            if len(matching) != 1:
                return dict(base, reason="ambiguous_depth_clusters")
            plausible = matching
            base["temporal_association"] = dict(method="recent_track_current_surface",
                prior_request_id=depth_hint["request_id"], prior_age_s=depth_hint["age_s"],
                current_points_required=True, distance_held=False)
        group, stats = plausible[0]
        z, spread = stats.depth, stats.spread
        # A nearer return assigned independently to another detection is not an
        # occlusion veto. Unexplained or own foreground still blocks ranging.
        if any(depth < z - max(.35, .025 * z) and
               (center[g] & ((owner[g] < 0) | (owner[g] == index))).sum() >= 3
               for g, depth in foreground):
            return dict(base, reason="foreground_occlusion")
        position = stats.position
        # Display only: evenly spaced indices across the complete selected
        # depth-ordered cluster. All association/statistics above use ALL points.
        # Use identical indices for XYZ and UV so a picked point stays aligned.
        preview_indices = group[np.linspace(0, len(group) - 1, min(256, len(group)), dtype=int)]
        return dict(base, reason="accepted", position=position.tolist(), support_points=len(group),
                    depth_spread_m=spread,
                    estimator="median_visible_surface", distance_origin="camera_optical_origin",
                    preview_points_camera_m=points[preview_indices].tolist(),
                    preview_pixels=uv[preview_indices].tolist())
