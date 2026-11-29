"""Bounded, frame-local indoor clutter suppression and reflector ranking.

These are geometric candidates, not a semantic wall/reflector classifier.
No static-motion rejection is used: the calibration reflector can be stationary.
"""
from math import degrees, isfinite

import cv2
import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree


def wall_members(detections):
    """Find extended XY line support; isolated strong returns are not walls."""
    if len(detections) < 4:
        return set()
    xy = np.asarray([item.position_xyz[:2] for item in detections], dtype=float)
    # Repeated detections at one location must not create false wall support.
    _, unique, inverse = np.unique(np.round(xy / .1), axis=0,
                                   return_index=True, return_inverse=True)
    points = xy[unique]
    pairs = cKDTree(points).query_pairs(1.5, output_type='ndarray')
    if not len(pairs):
        return set()
    graph = coo_matrix((np.ones(len(pairs)), (pairs[:, 0], pairs[:, 1])),
                       shape=(len(points), len(points)))
    count, labels = connected_components(graph, directed=False)
    wall = np.zeros(len(points), dtype=bool)
    for label in range(count):
        indices = np.flatnonzero(labels == label)
        if len(indices) < 4:
            continue
        group = points[indices]
        # OpenCV's robust Huber fit tolerates a foreground point near a wall.
        vx, vy, x, y = cv2.fitLine(group.astype(np.float32), cv2.DIST_HUBER,
                                  0, .01, .01).ravel()
        relative = group - [x, y]
        along = relative @ [vx, vy]
        perpendicular = np.abs(relative @ [-vy, vx])
        inliers = perpendicular <= .25
        if np.count_nonzero(inliers) >= 4 and np.ptp(along[inliers]) >= 2.0:
            wall[indices[inliers]] = True
    return set(np.flatnonzero(wall[inverse]).tolist())


def rank_candidates(candidates, scene, mode):
    """Return strongest-first candidates and suppression counts for one frame."""
    if mode not in ('indoor', 'outdoor'):
        raise ValueError('unknown reflector detection mode')
    candidates = [item for item in candidates
                  if all(isfinite(v) for v in (*item.position_xyz, item.rcs_dbsm))]
    wall_count = rear_count = 0
    if mode == 'indoor':
        support = [item for item in scene
                   if item.invalid_flags == 0 and item.confidence is not None
                   and item.confidence >= .5
                   and all(isfinite(v) for v in item.position_xyz)]
        wall_ids = {id(support[index]) for index in wall_members(support)}
        wall_count = sum(id(item) in wall_ids for item in candidates)
        candidates = [item for item in candidates if id(item) not in wall_ids]
        foreground = []
        for item in sorted(candidates, key=lambda item: item.range_m):
            # Same-bearing rear returns can be walls or multipath. This rule
            # deliberately favors foreground, without declaring the rear a wall.
            behind = any(
                near.rcs_dbsm >= 6.0 and item.range_m - near.range_m >= .75
                and abs(degrees(item.azimuth_rad - near.azimuth_rad)) <= 8.0
                for near in foreground)
            if behind:
                rear_count += 1
            else:
                foreground.append(item)
        candidates = foreground
    candidates.sort(key=lambda item: (-item.rcs_dbsm, -(item.confidence or 0), item.range_m))
    return candidates, dict(wall_suppressed=wall_count, rear_suppressed=rear_count)
