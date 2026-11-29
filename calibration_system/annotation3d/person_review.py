"""Explicit object-level Pedestrian approval; all other annotations are ignored.

Only confirm_person_objects writes, and only a new person_reviews.json ledger
plus its own lock. It must be called by an explicit human-facing action, never
an automatic candidate/model loop. Existing labels/reviews/auto stay untouched.
Collect is read-only and never interprets deletion, chairs or unlabeled space
as negative supervision. Existing valid full-frame human reviews may contribute
legacy positive objects, with explicit origin and ID deduplication.
"""
import copy
from datetime import datetime, timezone
import fcntl
import hashlib
import json
import math
from numbers import Real
from pathlib import Path

from . import dataset as d
from . import reviewed

SCHEMA = 'agps-annotation3d-person-reviews-v1'
SCOPE = 'cam1_front_person_objects'
ACTION = 'explicit_person_object_review_button'


def _digest(value):
    raw = json.dumps(value, ensure_ascii=False, sort_keys=True, separators=(',', ':'), allow_nan=False).encode()
    return hashlib.sha256(raw).hexdigest()


def _json(path, limit=8 * 1024**2):
    path = Path(path)
    if path.is_symlink():
        raise ValueError('review/label JSON must not be symlinked')
    with path.open('rb') as stream:
        raw = stream.read(limit + 1)
    if len(raw) > limit:
        raise ValueError('review/label JSON exceeds byte limit')
    return json.loads(raw), hashlib.sha256(raw).hexdigest()


def _component(value):
    if (not isinstance(value, str) or not value or value in ('.', '..')
            or '/' in value or '\\' in value):
        raise ValueError('scene/frame must be one nonempty path component')
    return value


def _ids(object_ids):
    if (not isinstance(object_ids, (list, tuple)) or not object_ids or len(object_ids) > 2048
            or any(not isinstance(v, str) or not v.strip() for v in object_ids)
            or len(set(object_ids)) != len(object_ids)):
        raise ValueError('explicit nonempty unique exact string object_ids required')
    return sorted(object_ids)


def _selected(labels, object_ids):
    if not isinstance(labels, list) or len(labels) > 2048:
        raise ValueError('invalid object label list')
    by_id = {}
    for obj in labels:
        if not isinstance(obj, dict) or not isinstance(obj.get('obj_id'), str) or not obj['obj_id'].strip():
            raise ValueError('labels require exact nonempty string obj_id')
        if obj['obj_id'] in by_id:
            raise ValueError('duplicate label ID makes object approval ambiguous')
        by_id[obj['obj_id']] = obj
    selected = []
    for object_id in object_ids:
        if object_id not in by_id:
            raise ValueError('approved object ID not present: ' + object_id)
        obj = by_id[object_id]
        if obj.get('obj_type') != 'Pedestrian':
            raise ValueError('only exact Pedestrian objects can be approved')
        values = [obj['psr'][group][axis] for group in ('position', 'scale', 'rotation') for axis in 'xyz']
        if any(not isinstance(v, Real) or isinstance(v, bool) or not math.isfinite(v) for v in values):
            raise ValueError('approved PSR numbers must be finite real numeric values')
        selected.append(obj)
    # Reuse the established metric z_bottom, positive extent, yaw-only checks.
    objects = reviewed.from_psr(selected)
    return objects, _digest(selected)


def _context(session, scene, frame_id):
    scene, frame_id = _component(scene), _component(frame_id)
    plan, plan_sha = _json(session / 'plan.json')
    d.verify_plan(plan)
    if plan.get('scope') != 'cam1_front_person_car':
        raise ValueError('sealed CAM01 front person/car source plan required')
    tasks = [t for t in plan['tasks'] if t['scene'] == scene and t['frame_id'] == frame_id]
    if len(tasks) != 1:
        raise ValueError('scene/frame must identify one exact sealed task')
    task = tasks[0]
    metadata_path = d.verify_sources(task)
    assets, assets_sha = _json(session / 'source_assets.json')
    if (assets.get('schema') != 'agps-annotation3d-source-assets-v1'
            or assets.get('source_plan_sha256') != plan_sha):
        raise ValueError('source assets do not seal the current plan')
    hashes = {str(session / 'plan.json'): plan_sha, str(session / 'source_assets.json'): assets_sha,
              str(metadata_path): task['metadata_sha256']}
    for ref in plan['dependencies']:
        hashes[str(d.local(ref['path']))] = ref['sha256']
    if 'export_sha256' in assets:
        export_path = session / 'export.json'
        if d.sha(export_path) != assets['export_sha256']:
            raise ValueError('sealed export report changed')
        hashes[str(export_path)] = assets['export_sha256']
    source_files = []
    for relative in (f'lidar/{frame_id}.pcd', f'camera/CAM01/{frame_id}.png',
                     'calib/camera/CAM01.json', f'label/{frame_id}.json'):
        path = session / 'viewer/data' / scene / relative
        if path.is_symlink() or not path.resolve().is_relative_to(session):
            raise ValueError('source asset escapes annotation session')
        key = str(path.relative_to(d.ROOT))
        expected = assets.get('files', {}).get(key)
        if not expected or d.sha(path) != expected:
            raise ValueError('source changed from sealed annotation export')
        source_files.append(dict(path=key, sha256=expected))
        hashes[str(path)] = expected
    label_root = session / 'annotations/edited'
    label = label_root / scene / (frame_id + '.json')
    if label.is_symlink() or not label.resolve().is_relative_to(session):
        raise ValueError('person approval labels escape annotation session')
    labels, label_sha = _json(label)
    hashes[str(label)] = label_sha
    return dict(plan=plan, task=task, labels=labels, label_path=str(label.relative_to(label_root)),
                label_sha256=label_sha, source_plan_sha256=plan_sha, source_assets_sha256=assets_sha,
                source_files=source_files, source_fingerprint=reviewed.source_fingerprint(source_files),
                source_task_sha256=_digest(task), geometry=copy.deepcopy(plan.get('geometry', {})), hashes=hashes)


def _unchanged(context):
    if any(d.sha(Path(path)) != expected for path, expected in context['hashes'].items()):
        raise ValueError('labels/source changed during person review validation')


def _ledger(session, context, allow_missing=False):
    path = session / 'person_reviews.json'
    if allow_missing and not path.exists():
        return dict(schema=SCHEMA, version=1, session=session.name, scope=SCOPE,
                    source_plan_sha256=context['source_plan_sha256'], automatic_approval=False,
                    negative_supervision=False, frames={})
    ledger, _ = _json(path)
    if (not isinstance(ledger, dict) or ledger.get('schema') != SCHEMA or type(ledger.get('version')) is not int
            or ledger['version'] != 1 or ledger.get('session') != session.name or ledger.get('scope') != SCOPE
            or ledger.get('source_plan_sha256') != context['source_plan_sha256']
            or ledger.get('automatic_approval') is not False or ledger.get('negative_supervision') is not False
            or not isinstance(ledger.get('frames'), dict)):
        raise ValueError('person approval ledger schema/session/plan mismatch')
    return ledger


def confirm_person_objects(session, scene, frame_id, object_ids, reviewer='agpc', *, expected_label_sha256):
    """EXPLICIT CALLER ACTION ONLY; merge valid same-snapshot approvals.

    No implicit object selection, inferred reviewer, batch frame traversal,
    source edits, or exhaustive-frame assertion. Earlier IDs survive ONLY when
    their entire original receipt still validates against this same snapshot.
    Edited
    labels must already exist. The mandatory browser snapshot hash must match
    the exact edited bytes being approved, including all unapproved objects.
    Returns the saved, source/hash-bound receipt. Never call from an ML loop.
    """
    if not isinstance(reviewer, str) or not reviewer.strip():
        raise ValueError('an explicit nonempty reviewer identity is required')
    if (not isinstance(expected_label_sha256, str) or len(expected_label_sha256) != 64
            or any(c not in '0123456789abcdef' for c in expected_label_sha256)):
        raise ValueError('expected_label_sha256 must be the exact browser snapshot SHA256')
    requested_ids = _ids(object_ids)
    session = d.output_session(session)
    if not session.is_dir():
        raise ValueError('existing sealed annotation session required')
    lock_path = session / '.person-reviews.lock'
    if lock_path.is_symlink():
        raise ValueError('person review lock must not be symlinked')
    with lock_path.open('a+b') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        context = _context(session, scene, frame_id)
        if context['label_sha256'] != expected_label_sha256:
            raise ValueError('edited label changed since browser snapshot; reload before approving')
        _selected(context['labels'], requested_ids)
        ledger = _ledger(session, context, allow_missing=True)
        previous = ledger['frames'].get(f'{scene}/{frame_id}')
        inherited = []
        object_approvals = {}
        if isinstance(previous, dict):
            try:
                _check_person_receipt(context, previous)
                inherited = previous['approved_object_ids']
                for object_id in inherited:
                    object_approvals[object_id] = copy.deepcopy(previous.get('object_approvals', {}).get(object_id,
                        dict(reviewer=previous['reviewer'], reviewed_at=previous['reviewed_at'],
                             label_sha256=previous['label_sha256'])))
            except (OSError, ValueError, KeyError, TypeError):
                # A changed label/source never implicitly reapproves old IDs.
                inherited = []
                object_approvals = {}
        ids = sorted(set(requested_ids) | set(inherited))
        _, objects_sha = _selected(context['labels'], ids)
        timestamp = datetime.now(timezone.utc).isoformat().replace('+00:00', 'Z')
        for object_id in requested_ids:
            object_approvals[object_id] = dict(reviewer=reviewer, reviewed_at=timestamp,
                                              label_sha256=context['label_sha256'])
        receipt = dict(scene=scene, frame_id=frame_id, partition=context['task']['partition'],
                       action=ACTION, scope=SCOPE, review_status='reviewed', human_verified=True,
                       exhaustive_within_scope=False, full_scene_3d_verified=False, negative_supervision=False,
                       reviewer=reviewer, reviewed_at=timestamp,
                       approved_object_ids=ids, approved_objects_sha256=objects_sha,
                       newly_confirmed_object_ids=requested_ids, object_approvals=object_approvals,
                       expected_label_sha256=expected_label_sha256,
                       label_path=context['label_path'], label_sha256=context['label_sha256'],
                       source_plan_sha256=context['source_plan_sha256'], source_assets_sha256=context['source_assets_sha256'],
                       source_task_sha256=context['source_task_sha256'], source_files=context['source_files'],
                       source_fingerprint=context['source_fingerprint'], geometry=context['geometry'])
        _unchanged(context)
        ledger['frames'][f'{scene}/{frame_id}'] = receipt
        ledger['updated_at'] = receipt['reviewed_at']
        d.write(session / 'person_reviews.json', ledger)
    return copy.deepcopy(receipt)


def revoke_person_objects(session, scene, frame_id):
    """Explicitly withdraw all positive-person approvals for this frame.

    Original reviews.json is NOT modified or globally revoked. A tombstone in
    person_reviews.json blocks legacy positive reimport in this person contract,
    including after a later confirmation of a smaller explicit subset. Revoking
    stale receipts is allowed; no label/source is being approved by this action.
    """
    scene, frame_id = _component(scene), _component(frame_id)
    session = d.output_session(session)
    if not session.is_dir():
        raise ValueError('existing annotation session required')
    lock_path = session / '.person-reviews.lock'
    if lock_path.is_symlink():
        raise ValueError('person review lock must not be symlinked')
    with lock_path.open('a+b') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        plan, plan_sha = _json(session / 'plan.json')
        if len([task for task in plan['tasks'] if task['scene'] == scene and task['frame_id'] == frame_id]) != 1:
            raise ValueError('scene/frame must identify one exact annotation task')
        path = session / 'person_reviews.json'
        if path.exists() or path.is_symlink():
            raw, _ = _json(path)
            ledger = _ledger(session, dict(source_plan_sha256=raw.get('source_plan_sha256')))
        else:
            ledger = dict(schema=SCHEMA, version=1, session=session.name, scope=SCOPE,
                          source_plan_sha256=plan_sha, automatic_approval=False, negative_supervision=False, frames={})
        key = f'{scene}/{frame_id}'
        previous = ledger['frames'].pop(key, None)
        timestamp = datetime.now(timezone.utc).isoformat().replace('+00:00', 'Z')
        event = dict(scene=scene, frame_id=frame_id, action='explicit_person_object_review_revocation',
                     revoked_at=timestamp, legacy_person_import_suppressed=True,
                     legacy_review_modified=False, scope=SCOPE)
        if previous is not None:
            event['previous_receipt_sha256'] = _digest(previous)
        ledger.setdefault('revoked_frames', {})[key] = event
        ledger['updated_at'] = timestamp
        d.write(path, ledger)
    return copy.deepcopy(dict(event, person_contract_revoked=True))


def _check_person_receipt(context, entry):
    task = context['task']
    if (entry.get('scene') != task['scene'] or entry.get('frame_id') != task['frame_id']
            or entry.get('partition') != task['partition'] or entry.get('action') != ACTION
            or entry.get('scope') != SCOPE or entry.get('review_status') != 'reviewed'
            or entry.get('human_verified') is not True or entry.get('exhaustive_within_scope') is not False
            or entry.get('full_scene_3d_verified') is not False or entry.get('negative_supervision') is not False
            or not isinstance(entry.get('reviewer'), str) or not entry['reviewer'].strip()):
        raise ValueError('explicit positive-person object receipt required')
    reviewed_at = datetime.fromisoformat(entry['reviewed_at'].replace('Z', '+00:00'))
    if reviewed_at.tzinfo is None:
        raise ValueError('person approval timestamp requires timezone')
    for key in ('label_path', 'label_sha256', 'source_plan_sha256', 'source_assets_sha256',
                'source_task_sha256', 'source_files', 'source_fingerprint', 'geometry'):
        if entry.get(key) != context[key]:
            raise ValueError('person receipt label/source binding changed: ' + key)
    ids = _ids(entry['approved_object_ids'])
    if entry.get('expected_label_sha256') != context['label_sha256']:
        raise ValueError('approved browser snapshot differs from current edited labels')
    objects, objects_sha = _selected(context['labels'], ids)
    if entry.get('approved_objects_sha256') != objects_sha:
        raise ValueError('approved object identity/content changed')
    if 'object_approvals' in entry:
        approvals = entry['object_approvals']
        if not isinstance(approvals, dict) or set(approvals) != set(ids):
            raise ValueError('per-object approval provenance differs from approved IDs')
        for approval in approvals.values():
            if (not isinstance(approval, dict) or not isinstance(approval.get('reviewer'), str)
                    or not approval['reviewer'].strip() or approval.get('label_sha256') != context['label_sha256']):
                raise ValueError('invalid per-object reviewer/snapshot provenance')
            if datetime.fromisoformat(approval['reviewed_at'].replace('Z', '+00:00')).tzinfo is None:
                raise ValueError('per-object approval timestamp requires timezone')
    _unchanged(context)
    return objects


def collect_person_reviews(session):
    """Read-only (plan, valid, invalid); merge only genuinely approved positives.

    Valid rows contain aligned approved_object_ids/person_boxes (lists of 7D
    z_bottom boxes), original task source/partition and provenance receipts.
    Unapproved retained chairs/objects and deleted boxes NEVER become negatives.
    Legacy full-frame receipts are rechecked by collect_reviewed, then reduced
    to Pedestrian positives with origin='legacy_frame_review'.
    """
    session = d.output_session(session)
    plan, legacy, invalid_legacy = reviewed.collect_reviewed(session)
    invalid = [dict(value, origin='legacy_frame_review') for value in invalid_legacy]
    merged = {}
    ledger_path = session / 'person_reviews.json'
    ledger, ledger_sha = None, None
    suppressed_legacy = set()
    if ledger_path.exists() or ledger_path.is_symlink():
        ledger = _ledger(session, dict(source_plan_sha256=d.sha(session / 'plan.json')))
        ledger_sha = d.sha(ledger_path)
        revoked = ledger.get('revoked_frames', {})
        if not isinstance(revoked, dict):
            raise ValueError('invalid person review revocation ledger')
        for key, event in revoked.items():
            if (not isinstance(event, dict) or key != f'{event.get("scene")}/{event.get("frame_id")}'
                    or event.get('action') != 'explicit_person_object_review_revocation'
                    or event.get('legacy_person_import_suppressed') is not True
                    or event.get('legacy_review_modified') is not False or event.get('scope') != SCOPE):
                raise ValueError('invalid person frame revocation receipt')
            suppressed_legacy.add(key)

    def add(task, labels_sha, objects, receipt, origin, context=None):
        if not objects:
            return
        key = (task['scene'], task['frame_id'])
        if key not in merged:
            merged[key] = dict(scene=task['scene'], frame_id=task['frame_id'], timestamp=task['timestamp'],
                partition=task['partition'], source=copy.deepcopy(task), labels_sha256=labels_sha,
                source_plan_sha256=d.sha(session / 'plan.json'), geometry=copy.deepcopy(plan.get('geometry', {})),
                scope=SCOPE, exhaustive_within_scope=False, full_scene_3d_verified=False,
                negative_supervision=False, human_verified_person_objects=True,
                reviews=[], _objects={}, _origins={})
        row = merged[key]
        if row['labels_sha256'] != labels_sha:
            raise ValueError('person/legacy receipts refer to different label snapshots')
        for obj in objects:
            object_id = obj['id']
            if object_id in row['_objects'] and row['_objects'][object_id]['box'] != obj['box']:
                raise ValueError('person/legacy approved boxes conflict')
            row['_objects'][object_id] = copy.deepcopy(obj)
            row['_origins'].setdefault(object_id, []).append(origin)
        row['reviews'].append(dict(origin=origin, receipt=copy.deepcopy(receipt)))
        row['review'] = copy.deepcopy(receipt)  # Explicit object receipt is preferred when both exist.
        if context is not None:
            row['source_assets_sha256'] = context['source_assets_sha256']
            row['source_hashes'] = copy.deepcopy(context['hashes'])

    for value in legacy:
        if f'{value["scene"]}/{value["frame_id"]}' in suppressed_legacy:
            continue
        try:
            context = _context(session, value['scene'], value['frame_id'])
            if context['label_sha256'] != value['review']['label_sha256']:
                raise ValueError('legacy label changed during collection')
            objects = [obj for obj in value['objects'] if obj['class_name'] == 'Pedestrian']
            _unchanged(context)
            add(value['source'], value['review']['label_sha256'], objects, value['review'], 'legacy_frame_review', context)
        except (OSError, ValueError, KeyError, TypeError) as exc:
            invalid.append(dict(scene=value['scene'], frame_id=value['frame_id'], origin='legacy_frame_review', reason=str(exc)))
    if ledger is not None:
        # Root-level malformed ledgers fail closed rather than appearing unreviewed.
        for key, entry in sorted(ledger['frames'].items()):
            scene = entry.get('scene') if isinstance(entry, dict) else None
            frame_id = entry.get('frame_id') if isinstance(entry, dict) else None
            try:
                if key != f'{scene}/{frame_id}':
                    raise ValueError('person ledger scene/frame key differs')
                context = _context(session, scene, frame_id)
                if context['plan'] != plan:
                    raise ValueError('plan changed during person collection')
                objects = _check_person_receipt(context, entry)
                add(context['task'], context['label_sha256'], objects, entry, 'person_object_review', context)
            except (OSError, ValueError, KeyError, TypeError) as exc:
                invalid.append(dict(scene=scene, frame_id=frame_id, origin='person_object_review', reason=str(exc)))
        if d.sha(ledger_path) != ledger_sha:
            raise ValueError('person approval ledger changed during collection')
    valid = []
    for row in merged.values():
        ids = sorted(row['_objects'])
        row['approved_object_ids'] = ids
        row['person_boxes'] = [row['_objects'][key]['box'] for key in ids]
        row['approval_origins'] = {key: sorted(set(row['_origins'][key])) for key in ids}
        origins = sorted({item['origin'] for item in row['reviews']})
        row['origin'] = 'person_object_review' if 'person_object_review' in origins else 'legacy_frame_review'
        row['review_sha256'] = _digest(row['review'])
        row.pop('_objects'); row.pop('_origins')
        valid.append(row)
    valid.sort(key=lambda value: (value['scene'], value['timestamp'], value['frame_id']))
    return copy.deepcopy(plan), valid, invalid
