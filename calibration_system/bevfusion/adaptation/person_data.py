"""Person-only explicit positive supervision; every unapproved region is ignored.

No absence labels, inferred chair labels, frame-completeness claim, or automatic
review. This does not train proposal initialization or box geometry.
"""
import copy
from pathlib import Path

from calibration_system.annotation3d import dataset as d
from calibration_system.annotation3d.person_review import collect_person_reviews
from .data import ROLES, POSITIVE_IOU, _boxes, _json_sha


def prepare_dataset(session):
    session = d.output_session(session)
    plan, valid, invalid = collect_person_reviews(session)
    if invalid:
        raise ValueError('invalid person review receipt(s): ' + str(invalid))
    if (plan.get('canonical_box_format') != 'x,y,z_bottom,dx,dy,dz,yaw'
            or plan.get('axes') != 'x_forward_y_left_z_up' or plan.get('units') != 'meters,radians'):
        raise ValueError('metric bottom-centered annotation plan required')
    hashes = {str(session/'plan.json'): d.sha(session/'plan.json'),
              str(session/'source_assets.json'): d.sha(session/'source_assets.json')}
    for name in ('reviews.json', 'person_reviews.json', 'export.json'):
        if (session/name).exists():
            hashes[str(session/name)] = d.sha(session/name)
    for ref in plan['dependencies']:
        hashes[str(d.local(ref['path']))] = ref['sha256']
    frames, excluded = [], []
    identities = {role: {'image': set(), 'cloud': set(), 'pairs': set()} for role in ROLES.values()}
    tasks = {(t['scene'], t['frame_id']): t for t in plan['tasks']}
    for record in valid:
        task = tasks[record['scene'], record['frame_id']]
        if task['partition'] not in ROLES:
            excluded.append(dict(frame_id=task['frame_id'], reason='not_training_or_historical_validation'))
            continue
        positives = _boxes(record['person_boxes']).tolist()
        if not positives:
            excluded.append(dict(frame_id=task['frame_id'], reason='no_explicit_person_positive'))
            continue
        receipt = record['review']
        label_path = session/'annotations/edited'/receipt['label_path']
        if d.sha(label_path) != receipt['label_sha256']:
            raise ValueError('approved person labels changed')
        hashes[str(label_path)] = receipt['label_sha256']
        for ref in receipt['source_files']:
            hashes[str(d.local(ref['path']))] = ref['sha256']
        role = ROLES[task['partition']]
        ids = identities[role]
        pair = task['image_sha256'], task['cloud_sha256']
        if pair in ids['pairs']:
            raise ValueError('duplicate reviewed pair cannot inflate person readiness')
        ids['pairs'].add(pair); ids['image'].add(pair[0]); ids['cloud'].add(pair[1])
        frames.append(dict(frame_id=task['frame_id'], scene=task['scene'], timestamp=task['timestamp'],
            partition=task['partition'], role=role, source=copy.deepcopy(task),
            positive_boxes=positives, protected_boxes=copy.deepcopy(positives), negative_boxes=[],
            negative_sources=[], review=copy.deepcopy(receipt), review_origin=record['origin'],
            approved_object_ids=record['approved_object_ids'], labels_sha256=receipt['label_sha256'],
            geometry=copy.deepcopy(plan['geometry']), geometry_profile_sha256=plan['geometry']['profile_sha256'],
            human_verified_selected_objects_only=True, full_scene_3d_verified=False))
    train, val = identities['training'], identities['historical_validation_seen']
    if train['image'] & val['image'] or train['cloud'] & val['cloud']:
        raise ValueError('training/historical validation image or cloud leakage')
    counts = dict(reviewed_frames=len(valid), included_frames=len(frames), excluded_frames=len(excluded))
    for role in ROLES.values():
        rows = [f for f in frames if f['role'] == role]
        counts[role] = dict(frames=len(rows), supervised_frames=len(rows), positive_frames=len(rows),
            positive_boxes=sum(len(f['positive_boxes']) for f in rows), negative_boxes=0, negative_frames=0,
            protected_boxes=sum(len(f['positive_boxes']) for f in rows))
    ready = counts['training']['positive_frames'] >= 8 and counts['historical_validation_seen']['positive_frames'] >= 4
    diagnostic = counts['training']['positive_boxes'] > 0
    _, again, errors = collect_person_reviews(session)
    if errors or _json_sha(again) != _json_sha(valid) or any(d.sha(Path(p)) != sha for p, sha in hashes.items()):
        raise ValueError('person sources/reviews changed during preparation')
    return dict(schema='bevfusion-person-positive-adaptation-data-v1', frames=frames, counts=counts,
        supervision_policy='person-positive', ready_for_fit=ready, diagnostic_ready=diagnostic,
        readiness=dict(ready_for_fit=ready, fit_ready=ready, diagnostic_ready=diagnostic,
            minimum_training_frames=8, minimum_historical_validation_frames=4,
            requires_positive_and_negative_boxes_in_both_roles=False, requires_positive_frames_in_both_roles=True,
            reason='person pilot review budget met' if ready else 'insufficient reviewed person frames; diagnostics only',
            independent_qa=False, automatic_deployment=False),
        excluded_frames=excluded, source_hashes=hashes, geometry=copy.deepcopy(plan['geometry']),
        scope='cam1_front_person_objects', background_policy='all unapproved objects/regions ignored; no negative supervision',
        negative_protection=dict(policy='no_negative_targets'),
        supervision_thresholds=dict(positive_iou=POSITIVE_IOU),
        validation_scope='seen historical positive objects only; no background precision or independent QA',
        full_scene_3d_verified=False, training_performed=False, automatic_deployment=False)
