"""Deterministic geometric association and explicitly unreviewed interpolation.

All boxes must already share one metric leveled coordinate system. Scores,
image confidence, boxes, classes and review states are never used as identity
truth or modified. Functions have no cross-call state. Scene/partition changes
reset association; callers should still process dataset splits separately.
"""
import copy
import hashlib
import json
import math
from numbers import Real

import numpy as np


def _number(value):
    return isinstance(value, Real) and not isinstance(value, (bool, np.bool_)) and math.isfinite(value)


def _scope(frame, scene_key, partition_key):
    keys = tuple(dict.fromkeys((scene_key, 'scene', 'sequence_id', partition_key, 'split')))
    result = []
    for key in keys:
        if key in frame:
            value = frame[key]
            if not isinstance(value, (str, int)) or isinstance(value, bool) or value == '':
                raise ValueError('scene/partition identity must be a nonempty string or integer')
            result.append((key, value))
    return tuple(result)


def _validate(frames, scene_key, partition_key):
    if not isinstance(frames, list):
        raise ValueError('frames must be a list')
    previous_scope = object()
    previous_time = None
    frame_ids = set()
    result = []
    block = -1
    for frame in frames:
        if not isinstance(frame, dict) or not isinstance(frame.get('frame_id'), str) or not frame['frame_id']:
            raise ValueError('each frame requires a nonempty frame_id')
        timestamp = frame.get('timestamp')
        if not _number(timestamp):
            raise ValueError('timestamp must be finite')
        scope = _scope(frame, scene_key, partition_key)
        if scope != previous_scope:
            block += 1
            previous_time, frame_ids = None, set()
        if previous_time is not None and timestamp <= previous_time:
            raise ValueError('timestamps must be strictly increasing within each contiguous scene/partition')
        if frame['frame_id'] in frame_ids:
            raise ValueError('duplicate frame_id within scene/partition')
        if not isinstance(frame.get('objects'), list):
            raise ValueError('frame objects must be a list')
        object_ids, track_ids, objects = set(), set(), []
        for obj in frame['objects']:
            if not isinstance(obj, dict):
                raise ValueError('objects must be dictionaries')
            for key in ('id', 'class_name'):
                if not isinstance(obj.get(key), str) or not obj[key]:
                    raise ValueError('objects require nonempty id/class_name')
            if obj['id'] in object_ids:
                raise ValueError('duplicate object id within a frame')
            object_ids.add(obj['id'])
            box = obj.get('box')
            if (not isinstance(box, (list, tuple, np.ndarray)) or np.shape(box) != (7,)
                    or not all(_number(v) for v in box) or any(v <= 0 for v in box[3:6])):
                raise ValueError('box must be finite x,y,z_bottom,dx,dy,dz,yaw with positive sizes')
            score = obj.get('score')
            if score is not None and (not _number(score) or not 0 <= score <= 1):
                raise ValueError('score must be None or a finite detector score in [0,1]')
            if 'review_status' in obj and not isinstance(obj['review_status'], str):
                raise ValueError('review_status must be a string')
            track_id = obj.get('track_id')
            if track_id is not None:
                if not isinstance(track_id, str) or not track_id or track_id in track_ids:
                    raise ValueError('track_id must be nonempty and unique within each frame')
                track_ids.add(track_id)
            objects.append(np.asarray(box, dtype=np.float64))
        result.append(dict(timestamp=float(timestamp), scope=scope, block=block, boxes=objects))
        frame_ids.add(frame['frame_id'])
        previous_scope, previous_time = scope, float(timestamp)
    return result


def _positive(name, value, allow_zero=False):
    if not _number(value) or (value < 0 if allow_zero else value <= 0):
        raise ValueError(name + ' must be finite and ' + ('nonnegative' if allow_zero else 'positive'))


def _parameters(max_gap_s, max_speed_m_s, max_scale_ratio, max_yaw_difference_rad):
    _positive('max_gap_s', max_gap_s)
    _positive('max_speed_m_s', max_speed_m_s)
    if not _number(max_scale_ratio) or max_scale_ratio <= 1:
        raise ValueError('max_scale_ratio must be finite and >1')
    if not _number(max_yaw_difference_rad) or not 0 < max_yaw_difference_rad <= math.pi:
        raise ValueError('max_yaw_difference_rad must be in (0,pi]')


def _center(box):
    return np.array([box[0], box[1], box[2] + box[5] / 2])


def _yaw_difference(a, b):
    return math.atan2(math.sin(b - a), math.cos(b - a))


def _shape_difference(a, b, max_scale_ratio, max_yaw_difference_rad):
    ratio = float(np.maximum(a[3:6] / b[3:6], b[3:6] / a[3:6]).max())
    yaw = abs(_yaw_difference(float(a[6]), float(b[6])))
    if ratio > max_scale_ratio or yaw > max_yaw_difference_rad:
        return None
    return ratio, yaw


def _assignment(cost):
    """Rectangular Hungarian assignment, deterministic lowest-column ties.

    Callers add one unmatched dummy column per detection; no invalid edge is
    forced. Complexity is polynomial and requires NumPy/stdlib only.
    """
    rows, columns = cost.shape
    if not rows:
        return []
    u, v = np.zeros(rows + 1), np.zeros(columns + 1)
    owner, path = np.zeros(columns + 1, dtype=int), np.zeros(columns + 1, dtype=int)
    for row in range(1, rows + 1):
        owner[0], column = row, 0
        best, used = np.full(columns + 1, np.inf), np.zeros(columns + 1, dtype=bool)
        while True:
            used[column] = True
            current_row = owner[column]
            candidate = cost[current_row - 1] - u[current_row] - v[1:]
            improved = (~used[1:]) & (candidate < best[1:])
            best[1:][improved] = candidate[improved]
            path[1:][improved] = column
            available = np.where(~used[1:], best[1:], np.inf)
            following = int(np.argmin(available)) + 1
            delta = best[following]
            u[owner[used]] += delta
            v[used] -= delta
            best[~used] -= delta
            column = following
            if owner[column] == 0:
                break
        while True:
            preceding = path[column]
            owner[column] = owner[preceding]
            column = preceding
            if column == 0:
                break
    result = [-1] * rows
    for column in range(1, columns + 1):
        if owner[column]:
            result[owner[column] - 1] = column - 1
    return result


def associate_tracks(frames, max_gap_s=1.5, max_distance_m=1.2, max_speed_m_s=3.0, *,
                     max_scale_ratio=1.8, max_yaw_difference_rad=math.pi / 2,
                     max_vertical_distance_m=.75, ambiguity_margin=.05, max_missed_frames=0,
                     scene_key='scene_id', partition_key='partition', track_prefix='track'):
    """Deep-copy frames and add track_id/association; never fuse detections.

    Distance gates use predicted 3D box centers and actual timestamps; speed
    uses observed displacement. Constant velocity starts after two matches.
    Near-tied row OR column associations split into fresh, explicitly ambiguous
    tracks, rather than asserting an identity. Default max_missed_frames=0
    starts a new track after occlusion; larger gaps always expire at max_gap_s.
    Scores (including None) and image_confidence are ignored and preserved.
    """
    _parameters(max_gap_s, max_speed_m_s, max_scale_ratio, max_yaw_difference_rad)
    _positive('max_distance_m', max_distance_m)
    _positive('max_vertical_distance_m', max_vertical_distance_m)
    _positive('ambiguity_margin', ambiguity_margin, allow_zero=True)
    if type(max_missed_frames) is not int or max_missed_frames < 0:
        raise ValueError('max_missed_frames must be a nonnegative integer')
    if not isinstance(track_prefix, str) or not track_prefix:
        raise ValueError('track_prefix must be nonempty')
    validated = _validate(frames, scene_key, partition_key)
    result = copy.deepcopy(frames)
    active, block, count, namespace = {}, None, 0, None
    for frame_index, (frame, data) in enumerate(zip(result, validated)):
        timestamp = data['timestamp']
        boundary = block != data['block']
        if boundary:
            active, block = {}, data['block']
            encoded = json.dumps([track_prefix, data['scope'], frame['frame_id'], timestamp], separators=(',', ':')).encode()
            namespace = hashlib.sha256(encoded).hexdigest()[:12]
        expired = bool(active)
        active = {key: value for key, value in active.items()
                  if timestamp - value['timestamp'] <= max_gap_s
                  and frame_index - value['frame_index'] - 1 <= max_missed_frames}
        expired = expired and not active
        tracks = sorted(active)
        order = sorted(range(len(frame['objects'])), key=lambda i: frame['objects'][i]['id'])
        costs = np.full((len(order), len(tracks)), np.inf)
        details = {}
        for row, index in enumerate(order):
            obj, box = frame['objects'][index], data['boxes'][index]
            center = _center(box)
            for column, track_id in enumerate(tracks):
                track = active[track_id]
                if obj['class_name'] != track['class_name']:
                    continue
                dt = timestamp - track['timestamp']
                shape = _shape_difference(track['box'], box, max_scale_ratio, max_yaw_difference_rad)
                delta = center - track['center']
                speed = float(np.linalg.norm(delta) / dt)
                predicted = track['center'] + (track['velocity'] * dt if track['velocity'] is not None else 0)
                error = float(np.linalg.norm(center - predicted))
                if shape is None or speed > max_speed_m_s or error > max_distance_m or abs(delta[2]) > max_vertical_distance_m:
                    continue
                ratio, yaw = shape
                cost = error / max_distance_m + .25 * math.log(ratio) / math.log(max_scale_ratio) + .1 * yaw / max_yaw_difference_rad
                costs[row, column] = cost
                details[row, column] = dict(cost=float(cost), dt_s=dt, prediction_error_m=error,
                    observed_distance_m=float(np.linalg.norm(delta)), speed_m_s=speed, scale_ratio=ratio,
                    yaw_difference_rad=yaw, velocity_prediction_used=track['velocity'] is not None,
                    missed_frames=frame_index - track['frame_index'] - 1)
        ambiguous_rows, ambiguous_tracks = set(), set()
        possible = {row: set() for row in range(len(order))}
        for row in range(len(order)):
            valid = np.flatnonzero(np.isfinite(costs[row]))
            if len(valid):
                near = valid[costs[row, valid] <= costs[row, valid].min() + ambiguity_margin]
                possible[row].update(near.tolist())
                if len(near) > 1:
                    ambiguous_rows.add(row)
                    ambiguous_tracks.update(near.tolist())
        for column in range(len(tracks)):
            valid = np.flatnonzero(np.isfinite(costs[:, column]))
            if len(valid):
                near = valid[costs[valid, column] <= costs[valid, column].min() + ambiguity_margin]
                if len(near) > 1:
                    ambiguous_rows.update(near.tolist())
                    ambiguous_tracks.add(column)
                    for row in near:
                        possible[int(row)].add(column)
        # Propagate near-tie conflicts so no other detection can claim an
        # uncertain predecessor while its competitor starts a fresh identity.
        changed = True
        while changed:
            changed = False
            for row in range(len(order)):
                if row in ambiguous_rows or possible[row] & ambiguous_tracks:
                    before = (len(ambiguous_rows), len(ambiguous_tracks))
                    ambiguous_rows.add(row)
                    ambiguous_tracks.update(possible[row])
                    changed |= before != (len(ambiguous_rows), len(ambiguous_tracks))
        assignment_cost = np.where(np.isfinite(costs), costs, 1e12)
        for row in ambiguous_rows:
            assignment_cost[row] = 1e12
        for column in ambiguous_tracks:
            assignment_cost[:, column] = 1e12
        assignment_cost = np.column_stack((assignment_cost, np.full((len(order), len(order)), 1e6)))
        assignment = _assignment(assignment_cost)
        next_active = {key: value for column, key in enumerate(tracks) if column not in ambiguous_tracks
                       for value in [active[key]]}
        for row, index in enumerate(order):
            obj, box = frame['objects'][index], data['boxes'][index]
            column = assignment[row]
            matched = column < len(tracks) and assignment_cost[row, column] < 1e6
            association = dict(method='class_geometry_constant_velocity', identity_confirmed=False,
                               review_required=True, scene_partition=dict(data['scope']))
            if matched:
                track_id = tracks[column]
                track = active[track_id]
                velocity = (_center(box) - track['center']) / (timestamp - track['timestamp'])
                association.update(status='matched', previous_frame_id=track['frame_id'],
                                   previous_object_id=track['object_id'], **details[row, column])
            else:
                count += 1
                track_id = f'{track_prefix}-{namespace}-{count:06d}'
                velocity = None
                candidates = sorted(tracks[c] for c in possible[row])
                association.update(status='ambiguous' if row in ambiguous_rows else 'new',
                                   candidate_track_ids=candidates,
                                   reason='near_tied_identity_candidates' if row in ambiguous_rows else
                                          'scene_partition_or_sequence_start' if boundary else
                                          'occlusion_or_time_gap' if expired else 'no_valid_predecessor')
            obj['track_id'], obj['association'] = track_id, association
            next_active[track_id] = dict(timestamp=timestamp, frame_index=frame_index, frame_id=frame['frame_id'],
                                         object_id=obj['id'], class_name=obj['class_name'], box=box.copy(),
                                         center=_center(box), velocity=velocity)
        active = next_active
    return result


def generate_interpolation_proposals(frames, max_gap_s=1.5, *, max_speed_m_s=3.0,
                                     max_scale_ratio=1.8, max_yaw_difference_rad=math.pi / 2,
                                     reviewed_statuses=('reviewed', 'approved', 'accepted'),
                                     scene_key='scene_id', partition_key='partition'):
    """Append proposals only to existing missing frames between reviewed keys.

    Endpoints must share a track/class and contiguous scene/partition. No
    extrapolation or synthetic timestamps/frames. Generated score is ALWAYS
    None: detector scores and image confidence do not certify an interpolated
    3D box. Yaw takes the shortest 2*pi path. Repeated application is idempotent.
    """
    _parameters(max_gap_s, max_speed_m_s, max_scale_ratio, max_yaw_difference_rad)
    statuses = tuple(reviewed_statuses)
    if (not statuses or any(not isinstance(s, str) or not s for s in statuses)
            or set(statuses) & {'unreviewed', 'rejected', 'pending'}):
        raise ValueError('reviewed_statuses must explicitly identify reviewed/approved annotations')
    validated = _validate(frames, scene_key, partition_key)
    result = copy.deepcopy(frames)
    observations = {}
    for index, (frame, data) in enumerate(zip(frames, validated)):
        for obj in frame['objects']:
            if obj.get('track_id'):
                observations.setdefault((data['block'], obj['track_id']), []).append((index, obj))
    for (block, track_id), values in sorted(observations.items()):
        reviewed = [(index, obj) for index, obj in values if obj.get('review_status') in statuses
                    and obj.get('source') != 'temporal_interpolation']
        for (left_i, left), (right_i, right) in zip(reviewed, reviewed[1:]):
            dt = validated[right_i]['timestamp'] - validated[left_i]['timestamp']
            if not 0 < dt <= max_gap_s or left['class_name'] != right['class_name']:
                continue
            if any(obj['class_name'] != left['class_name'] for index, obj in values if left_i <= index <= right_i):
                continue
            a, b = np.asarray(left['box'], dtype=float), np.asarray(right['box'], dtype=float)
            if (_shape_difference(a, b, max_scale_ratio, max_yaw_difference_rad) is None
                    or np.linalg.norm(_center(b) - _center(a)) / dt > max_speed_m_s):
                continue
            for index in range(left_i + 1, right_i):
                frame, data = result[index], validated[index]
                if data['block'] != block or any(obj.get('track_id') == track_id for obj in frame['objects']):
                    continue
                alpha = (data['timestamp'] - validated[left_i]['timestamp']) / dt
                box = (a * (1 - alpha) + b * alpha)
                box[6] = (a[6] + alpha * _yaw_difference(float(a[6]), float(b[6])) + math.pi) % (2 * math.pi) - math.pi
                identity = json.dumps([block, track_id, frame['frame_id'], left['id'], right['id']], separators=(',', ':')).encode()
                object_id = 'interpolation-' + hashlib.sha256(identity).hexdigest()[:24]
                if any(obj['id'] == object_id for obj in frame['objects']):
                    raise ValueError('interpolation id collides with an existing annotation')
                frame['objects'].append(dict(id=object_id, class_name=left['class_name'], box=box.tolist(),
                    score=None, source='temporal_interpolation', review_status='unreviewed', track_id=track_id,
                    source_keyframe_ids=[frames[left_i]['frame_id'], frames[right_i]['frame_id']],
                    source_object_ids=[left['id'], right['id']],
                    association=dict(status='interpolation_proposal', review_required=True, is_ground_truth=False,
                                     alpha=float(alpha), interval_s=dt, endpoint_scores=[left.get('score'), right.get('score')],
                                     endpoint_review_statuses=[left['review_status'], right['review_status']],
                                     scene_partition=dict(data['scope']))))
    return result
