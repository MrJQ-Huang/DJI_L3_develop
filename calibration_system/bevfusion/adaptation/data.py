"""Strict CPU data preparation; unreviewed space is ALWAYS ignored.

Human receipts cover only CAM01 front person/car scope. They do not establish
full-scene 3D absence, independent validation, or automatic deployment approval.
Only explicitly deleted original BF-L Pedestrian proposals far from every
confirmed box provide hard negatives. No generic/background query mining.
"""
import copy
import hashlib
import json
import math
from pathlib import Path

import numpy as np

from calibration_system.annotation3d import dataset as annotation_dataset
from calibration_system.annotation3d import reviewed

POSITIVE_IOU = .35
NEGATIVE_IOU = .5
PROTECTED_IOU = .05
PROTECTED_DISTANCE_M = .75
ROLES = {'historical_adjustment': 'training', 'historical_holdout': 'historical_validation_seen'}


def _boxes(values):
    array = np.asarray(values, dtype=np.float64)
    if array.size == 0 and (array.shape == (0,) or array.shape == (0, 7)):
        return np.empty((0, 7), dtype=np.float64)
    if (array.ndim != 2 or array.shape[1] != 7 or not np.isfinite(array).all()
            or np.any(array[:, 3:6] <= 0)):
        raise ValueError('finite Nx7 bottom-centered metric boxes with positive sizes required')
    return array


def _box(value):
    return _boxes([value])[0]


def _cross(a, b):
    return float(a[0] * b[1] - a[1] * b[0])


def _rectangle(box):
    x, y, _, dx, dy, _, yaw = box
    c, s = math.cos(yaw), math.sin(yaw)
    local = np.array([[-dx / 2, -dy / 2], [dx / 2, -dy / 2], [dx / 2, dy / 2], [-dx / 2, dy / 2]])
    return local @ np.array([[c, -s], [s, c]]).T + [x, y]


def _intersection(subject, clip):
    polygon = list(subject)
    for a, b in zip(clip, np.roll(clip, -1, axis=0)):
        if not polygon:
            break
        output = []
        previous = polygon[-1]
        previous_side = _cross(b - a, previous - a)
        for current in polygon:
            side = _cross(b - a, current - a)
            inside, previous_inside = side >= -1e-12, previous_side >= -1e-12
            if inside != previous_inside:
                denominator = previous_side - side
                if abs(denominator) > 1e-15:
                    output.append(previous + (previous_side / denominator) * (current - previous))
            if inside:
                output.append(current)
            previous, previous_side = current, side
        polygon = output
    return polygon


def oriented_iou_3d(box_a, box_b):
    """Yaw-oriented XY convex intersection × exact bottom-centered Z overlap."""
    a, b = _box(box_a), _box(box_b)
    height = max(0., min(a[2] + a[5], b[2] + b[5]) - max(a[2], b[2]))
    if height <= 0:
        return 0.
    # Translate together to reduce cancellation for large world XY coordinates.
    origin = (a[:2] + b[:2]) / 2
    polygon = _intersection(_rectangle(a) - origin, _rectangle(b) - origin)
    if len(polygon) < 3:
        return 0.
    p = np.asarray(polygon)
    area = abs(float(np.dot(p[:, 0], np.roll(p[:, 1], -1)) - np.dot(p[:, 1], np.roll(p[:, 0], -1)))) / 2
    va, vb = float(np.prod(a[3:6])), float(np.prod(b[3:6]))
    if not math.isfinite(va + vb):
        raise ValueError('box volume exceeds finite numeric range')
    intersection = min(area * height, va, vb)
    return float(np.clip(intersection / (va + vb - intersection), 0., 1.))


def pairwise_iou_3d(boxes_a, boxes_b):
    a, b = _boxes(boxes_a), _boxes(boxes_b)
    result = np.zeros((len(a), len(b)), dtype=np.float64)
    for i, first in enumerate(a):
        for j, second in enumerate(b):
            result[i, j] = oriented_iou_3d(first, second)
    return result


def _centers(boxes):
    result = boxes[:, :3].copy()
    result[:, 2] += boxes[:, 5] / 2
    return result


def _safe_negative(box, protected):
    if not len(protected):
        return True
    distance = np.linalg.norm(_centers(protected) - _centers(np.asarray([box]))[0], axis=1)
    overlaps = pairwise_iou_3d([box], protected)[0]
    return bool(np.all(distance > PROTECTED_DISTANCE_M) and np.all(overlaps < PROTECTED_IOU))


def assign_supervision(query_boxes, frame):
    """Pedestrian query targets: positive 1, explicitly reviewed negative 0, ignore -1.

    No nearest-GT/background fallback. All confirmed classes protect negatives;
    positive-vs-negative overlap conflicts stay ignored. This function never
    changes the frame or queries and performs no torch/model operations.
    """
    queries = _boxes(query_boxes)
    positives = _boxes(frame['positive_boxes'])
    negatives = _boxes(frame['negative_boxes'])
    protected = _boxes(frame['protected_boxes'])
    # Even a caller omitting a Pedestrian from protected_boxes cannot turn it
    # into background: positive boxes are always protected as well.
    protected = np.concatenate((protected, positives), axis=0)
    targets = np.full(len(queries), -1, dtype=np.float32)
    positive = (pairwise_iou_3d(queries, positives) >= POSITIVE_IOU).any(axis=1)
    negative = (pairwise_iou_3d(queries, negatives) >= NEGATIVE_IOU).any(axis=1)
    for index, query in enumerate(queries):
        if positive[index] and negative[index]:
            continue
        if positive[index]:
            targets[index] = 1
        elif negative[index] and _safe_negative(query, protected):
            targets[index] = 0
    return dict(targets=targets, positive_indices=np.flatnonzero(targets == 1).astype(np.int64),
                negative_indices=np.flatnonzero(targets == 0).astype(np.int64))


def _json_sha(value):
    data = json.dumps(value, ensure_ascii=False, sort_keys=True, separators=(',', ':'), allow_nan=False).encode()
    return hashlib.sha256(data).hexdigest()


def _psr(obj):
    x, y, z, dx, dy, dz, yaw = _box(obj['box']).tolist()
    score = obj.get('score')
    if score is not None and (not isinstance(score, (int, float)) or isinstance(score, bool)
                              or not math.isfinite(score) or not 0 <= score <= 1):
        raise ValueError('auto proposal score must be native finite score or None')
    shown = '无3D分数' if score is None else f'{score:.2f}'
    return dict(psr=dict(position=dict(x=x, y=y, z=z + dz / 2), scale=dict(x=dx, y=dy, z=dz),
                         rotation=dict(x=0., y=0., z=yaw)), obj_type=obj['class_name'],
                obj_id=str(obj['track_id']), obj_attr=f'待复核 | {obj["source"]} | {shown}')


def _auto_frame(session, task, assets, hashes):
    d = annotation_dataset
    fid = task['frame_id']
    if Path(fid).name != fid or fid in ('.', '..'):
        raise ValueError('unsafe frame id')
    path = session / 'annotations/auto' / (fid + '.json')
    if path.is_symlink():
        raise ValueError('auto annotation must not be symlinked')
    auto = d.read(path)
    for key in ('frame_id', 'timestamp', 'scene', 'partition'):
        if auto.get(key) != task[key]:
            raise ValueError('auto annotation task identity changed: ' + key)
    if auto.get('source') != task or auto.get('scope') != 'cam1_front_person_car':
        raise ValueError('auto source metadata/scope changed')
    original = session / 'viewer/data' / task['scene'] / 'label' / (fid + '.json')
    relative = str(original.relative_to(d.ROOT))
    expected = assets['files'].get(relative)
    if not expected or d.sha(original) != expected or auto.get('viewer_label_sha256') != expected:
        raise ValueError('auto annotation does not bind original sealed labels')
    objects = auto.get('objects')
    if not isinstance(objects, list) or len({str(o['track_id']) for o in objects}) != len(objects):
        raise ValueError('auto original track identities must be unique')
    if [_psr(obj) for obj in objects] != d.read(original):
        raise ValueError('auto geometry/class/source changed from sealed viewer labels')
    hashes[str(path)] = d.sha(path)
    hashes[str(original)] = expected
    return auto


def _teacher(session, task, plan, plan_sha, auto, hashes):
    d = annotation_dataset
    folder = session / 'predictions/bevfusion_l'
    run_path, path = folder / 'run.json', folder / (task['frame_id'] + '.json')
    if run_path.is_symlink() or path.is_symlink():
        raise ValueError('native teacher sources must not be symlinked')
    run, value = d.read(run_path), d.read(path)
    if (run.get('schema') != 'agps-annotation3d-sealed-teacher-v1' or run.get('teacher') != 'bevfusion_l'
            or run.get('plan_sha256') != plan_sha or run.get('files', {}).get(path.name) != d.sha(path)):
        raise ValueError('sealed BF-L teacher binding changed')
    bindings = dict(frame_id=task['frame_id'], teacher='bevfusion_l', plan_sha256=plan_sha,
                    source_metadata_sha256=task['metadata_sha256'], image_sha256=task['image_sha256'],
                    cloud_sha256=task['cloud_sha256'], ground_truth=False)
    if any(value.get(key) != expected for key, expected in bindings.items()):
        raise ValueError('BF-L teacher task/source metadata changed')
    geometry = value.get('geometry', {})
    for key in ('profile_sha256', 'model_ref', 'T_model_from_lidar'):
        if geometry.get(key) != plan['geometry'].get(key):
            raise ValueError('BF-L teacher model coordinates/profile differ: ' + key)
    evidence = auto.get('evidence', {}).get('bevfusion', {})
    if evidence != dict(path=str(path.relative_to(d.ROOT)), sha256=d.sha(path)):
        raise ValueError('auto native teacher evidence changed')
    prediction = value['prediction']
    native = prediction.get('native_prediction')
    if native is not None:
        boxes, scores = native['boxes'], native['scores']
        classes = [native['classes'][label] for label in native['labels']]
    else:
        boxes, scores = prediction['boxes'], prediction['scores']
        classes = [prediction['classes'][label] for label in prediction['labels']]
    if not len(boxes) == len(scores) == len(classes):
        raise ValueError('native BF-L proposal lengths differ')
    for obj in auto['objects']:
        if obj.get('source') != 'bevfusion_l' or obj.get('class_name') != 'Pedestrian':
            continue
        index = obj.get('proposal_index')
        if (type(index) is not int or not 0 <= index < len(boxes)
                or classes[index] not in ('pedestrian', 'Pedestrian')
                or obj['id'] != f'bevfusion_l_{index:03d}'
                or obj.get('score_kind') != 'native_3d_model_score'
                or obj['score'] is None or obj['score'] != scores[index]
                or list(obj['box']) != list(boxes[index][:7])):
            raise ValueError('deleted candidate must be an exact original native BF-L Pedestrian proposal')
    hashes[str(run_path)], hashes[str(path)] = d.sha(run_path), d.sha(path)


def prepare_dataset(session):
    """Read-only sealed human supervision; invalid receipts fail the whole call.

    Existing sessions seal viewer labels rather than auto JSON bytes. Auto is
    therefore checked against the original sealed PSR/source tags AND native
    sealed teacher before use, then its full SHA is included in returned hashes.
    No data, receipts, metadata, source predictions or online files are written.
    """
    d = annotation_dataset
    session = d.output_session(session)
    plan, valid, invalid = reviewed.collect_reviewed(session)
    if invalid:
        raise ValueError('invalid human review receipt(s): ' + json.dumps(invalid, ensure_ascii=False))
    if (plan.get('schema') != 'agps-annotation3d-plan-v1' or plan.get('scope') != 'cam1_front_person_car'
            or plan.get('canonical_box_format') != 'x,y,z_bottom,dx,dy,dz,yaw'
            or plan.get('units') != 'meters,radians' or plan.get('axes') != 'x_forward_y_left_z_up'):
        raise ValueError('sealed metric front-scope annotation plan required')
    plan_path, ledger_path, assets_path = session / 'plan.json', session / 'reviews.json', session / 'source_assets.json'
    plan_sha, assets = d.sha(plan_path), d.read(assets_path)
    if (assets.get('schema') != 'agps-annotation3d-source-assets-v1'
            or assets.get('source_plan_sha256') != plan_sha):
        raise ValueError('source assets were sealed against another plan')
    geometry = plan['geometry']
    profile_refs = [ref for ref in plan['dependencies'] if ref['sha256'] == geometry.get('profile_sha256')
                    and '/bevfusion/geometry/' in '/' + ref['path']]
    if len(profile_refs) != 1 or not geometry.get('model_ref') or not geometry.get('T_model_from_lidar'):
        raise ValueError('annotation plan must bind one BEVFusion geometry profile')
    hashes = {str(plan_path): plan_sha, str(assets_path): d.sha(assets_path)}
    if 'export_sha256' in assets:
        export_path = session / 'export.json'
        if d.sha(export_path) != assets['export_sha256']:
            raise ValueError('sealed annotation export report changed')
        hashes[str(export_path)] = assets['export_sha256']
    if ledger_path.exists():
        hashes[str(ledger_path)] = d.sha(ledger_path)
    for ref in plan['dependencies']:
        hashes[str(d.local(ref['path']))] = ref['sha256']  # collect_reviewed verified every dependency.
    frames, excluded = [], []
    identities = {role: {'image': set(), 'cloud': set(), 'pairs': set()} for role in ROLES.values()}
    tasks = {(task['scene'], task['frame_id']): task for task in plan['tasks']}
    if len(tasks) != len(plan['tasks']) or len({task['frame_id'] for task in plan['tasks']}) != len(plan['tasks']):
        raise ValueError('annotation plan frame identities must be unique')
    for record in valid:
        task = tasks[record['scene'], record['frame_id']]
        partition = task['partition']
        if partition not in ROLES:
            excluded.append(dict(frame_id=task['frame_id'], partition=partition, reason='not_an_authorized_training_or_historical_validation_partition'))
            continue
        role, receipt = ROLES[partition], record['review']
        auto = _auto_frame(session, task, assets, hashes)
        _teacher(session, task, plan, plan_sha, auto, hashes)
        protected = _boxes([obj['box'] for obj in record['objects']])
        positives = [obj['box'] for obj in record['objects'] if obj['class_name'] == 'Pedestrian']
        surviving_ids = {str(obj['track_id']) for obj in record['objects']}
        negative_boxes, negative_sources, ignored = [], [], []
        for obj in auto['objects']:
            if str(obj['track_id']) in surviving_ids:
                continue
            if obj.get('source') != 'bevfusion_l' or obj.get('class_name') != 'Pedestrian':
                ignored.append(dict(id=obj['id'], reason='deleted_non_native_or_non_pedestrian_candidate_is_not_background'))
                continue
            if not _safe_negative(_box(obj['box']), protected):
                ignored.append(dict(id=obj['id'], reason='deleted_duplicate_or_near_confirmed_box'))
                continue
            negative_boxes.append(copy.deepcopy(obj['box']))
            negative_sources.append(dict(id=obj['id'], track_id=obj['track_id'], source=obj['source'],
                                         proposal_index=obj['proposal_index'], native_score=obj['score']))
        ids = identities[role]
        pair = (task['image_sha256'], task['cloud_sha256'])
        if pair in ids['pairs']:
            raise ValueError('duplicate reviewed input pair cannot inflate readiness counts')
        ids['pairs'].add(pair)
        ids['image'].add(pair[0]); ids['cloud'].add(pair[1])
        label_root = d.local(d.read(ledger_path)['output_root'])
        label_path = label_root / receipt['label_path']
        hashes[str(label_path)] = receipt['label_sha256']
        for ref in receipt['source_files']:
            hashes[str(d.local(ref['path']))] = ref['sha256']
        frames.append(dict(frame_id=task['frame_id'], timestamp=task['timestamp'], scene=task['scene'],
            partition=partition, role=role, source=copy.deepcopy(task), positive_boxes=copy.deepcopy(positives),
            protected_boxes=protected.tolist(), negative_boxes=negative_boxes, negative_sources=negative_sources,
            ignored_deleted_candidates=ignored, review=copy.deepcopy(receipt), source_plan_sha256=plan_sha,
            review_sha256=_json_sha(receipt), labels_sha256=receipt['label_sha256'],
            auto_sha256=hashes[str(session / 'annotations/auto' / (task['frame_id'] + '.json'))],
            geometry=copy.deepcopy(geometry), geometry_profile_sha256=geometry['profile_sha256'],
            human_verified_within_scope=True, full_scene_3d_verified=False))
    training, validation = identities['training'], identities['historical_validation_seen']
    if training['image'] & validation['image'] or training['cloud'] & validation['cloud']:
        raise ValueError('training/historical validation image or cloud leakage')
    counts = dict(reviewed_frames=len(valid), included_frames=len(frames), excluded_frames=len(excluded))
    for role in ROLES.values():
        rows = [f for f in frames if f['role'] == role]
        counts[role] = dict(frames=len(rows), supervised_frames=sum(bool(f['positive_boxes'] or f['negative_boxes']) for f in rows),
            positive_boxes=sum(len(f['positive_boxes']) for f in rows), negative_boxes=sum(len(f['negative_boxes']) for f in rows),
            protected_boxes=sum(len(f['protected_boxes']) for f in rows),
            positive_frames=sum(bool(f['positive_boxes']) for f in rows), negative_frames=sum(bool(f['negative_boxes']) for f in rows))
    fit_ready = (counts['training']['supervised_frames'] >= 8
                 and counts['historical_validation_seen']['supervised_frames'] >= 4
                 and all(counts[role]['positive_boxes'] > 0 and counts[role]['negative_boxes'] > 0 for role in ROLES.values()))
    diagnostic_ready = counts['training']['positive_boxes'] > 0 and counts['training']['negative_boxes'] > 0
    readiness = dict(diagnostic_ready=diagnostic_ready, ready_for_fit=fit_ready, fit_ready=fit_ready,
        minimum_training_frames=8, minimum_historical_validation_frames=4,
        requires_positive_and_negative_boxes_in_both_roles=True,
        reason='minimum reviewed scoped supervision met' if fit_ready else 'insufficient reviewed supervision; diagnostics only' if diagnostic_ready else 'no diagnostic training positive/negative pair',
        independent_qa=False, automatic_deployment=False)
    # Revalidate receipts/dependencies after all reads and reject concurrent edits.
    _, again, invalid = reviewed.collect_reviewed(session)
    if invalid or _json_sha(again) != _json_sha(valid) or any(d.sha(Path(p)) != expected for p, expected in hashes.items()):
        raise ValueError('annotation sources/reviews changed during dataset preparation')
    return dict(schema='bevfusion-reviewed-pedestrian-adaptation-data-v1', frames=frames, counts=counts,
        readiness=readiness, ready_for_fit=fit_ready, diagnostic_ready=diagnostic_ready, excluded_frames=excluded,
        source_plan_sha256=plan_sha, reviews_sha256=d.sha(ledger_path) if ledger_path.exists() else None,
        source_assets_sha256=d.sha(assets_path), source_hashes=hashes, geometry=copy.deepcopy(geometry),
        scope='cam1_front_person_car', background_policy='only explicitly deleted original native BF-L Pedestrian proposals',
        negative_protection=dict(center_distance_m=PROTECTED_DISTANCE_M, maximum_iou=PROTECTED_IOU),
        supervision_thresholds=dict(positive_iou=POSITIVE_IOU, negative_iou=NEGATIVE_IOU),
        validation_scope='historical_validation_seen; correlated and already seen, not independent QA',
        full_scene_3d_verified=False, training_performed=False, automatic_deployment=False)
