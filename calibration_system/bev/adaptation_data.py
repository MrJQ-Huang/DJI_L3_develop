"""CPU-only, reference-only historical adaptation tasks; never infer 3D truth.

The JSON schema describes shape; validate_manifest additionally verifies source
bytes, frozen roles, acquisition partitions and image/cloud leakage. No torch,
model, runtime control, calibration or recording writes belong in this module.
"""
from collections import Counter
from copy import deepcopy
from datetime import datetime
import hashlib
import json
import math
from pathlib import Path
import re


WALKING = 'data/bev/recordings/walking__present__operator-walking-20261105__20261105T114821.903127Z__0656da0a'
NEGATIVE = 'data/bev/field-sessions/standing__unknown__cam1-person-missing-20261109__20261109T082100.931717Z__84231344'
DEFAULT_SOURCES = {
    'walking_manifest': WALKING + '/manifest.json',
    'walking_index': WALKING + '/frames.jsonl',
    'negative_manifest': NEGATIVE + '/manifest.json',
    'negative_index': NEGATIVE + '/frames.jsonl',
    'split': 'data/bev/verification/walking-analysis/completed-clip-v2/temporal-split.json',
    'rois': 'data/bev/verification/walking-analysis/manual-visual/coarse-person-rois.json',
    'negative_plan': 'data/bev/verification/adaptation-20261110/negative-plan.json',
    'negative_contact': 'data/bev/verification/adaptation-20261110/negative-contact.png',
    'calibration_plan': 'data/bev/runtime/walking-comparison/adabn-plan-20261110/plan.json',
}
NEGATIVE_SELECTION = [1, 8, 16, 23, 32, 41]
NEGATIVE_CHECK = [5, 12, 20, 27, 38, 45]
ROLES = ('roi_evaluation', 'negative_selection', 'negative_check', 'unlabeled_calibration')
IDENTITY = ('request_id', 'camera', 'serial', 'generation', 'frame_id', 'image_sha256')
LIMITATIONS = [
    'Historical sampled frames, not continuous video; unsampled frames remain unknown.',
    'One walking clip and one short negative clip have correlated scenes and subjects; no unseen-scene acceptance.',
    'Keep original adjustment/embargo/holdout assignments; evaluation reservation does not create a new independent holdout.',
    'Repeated historical holdout use invalidates an untouched-holdout claim. Never tune on check/holdout.',
    'Coarse operator-only 2D ROIs omit background people and are not exhaustive annotations or 3D ground truth.',
    'Empty visible camera images do not establish full-scene, all-class 3D absence, including occluded/out-of-view objects.',
    'Calibration follows the pre-fit Main plan: uniform eligible paired-frame indices, only approximately uniform acquisition times.',
]


def local(root, relative):
    if (not isinstance(relative, str) or not relative or Path(relative).is_absolute()
            or '..' in Path(relative).parts or Path(relative).as_posix() != relative):
        raise ValueError('expected canonical repo-relative path')
    root = Path(root).resolve()
    path = (root / relative).resolve()
    if path == root or not path.is_relative_to(root):
        raise ValueError('path escapes repository')
    return path


def sha256(path):
    digest = hashlib.sha256()
    with Path(path).open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            digest.update(block)
    return digest.hexdigest()


def read_json(path):
    # Metadata only. Raw images/clouds are streamed for hashing, never decoded here.
    with Path(path).open('rb') as stream:
        data = stream.read(8 * 1024 * 1024 + 1)
    if len(data) > 8 * 1024 * 1024:
        raise ValueError('metadata exceeds 8 MiB budget')
    return json.loads(data)


def reference(root, relative):
    return dict(path=relative, sha256=sha256(local(root, relative)))


def verify_reference(root, ref):
    if (not isinstance(ref, dict) or set(ref) != {'path', 'sha256'}
            or not isinstance(ref['sha256'], str) or not re.fullmatch('[0-9a-f]{64}', ref['sha256'])):
        raise ValueError('invalid hashed reference')
    path = local(root, ref['path'])
    if path.stat().st_size > 64 * 1024 * 1024:
        raise ValueError('source file exceeds 64 MiB budget: ' + ref['path'])
    if sha256(path) != ref['sha256']:
        raise ValueError('source hash mismatch: ' + ref['path'])
    return path


def unreviewed():
    return dict(status='unreviewed', reviewer=None, reviewed_at=None, scope=None, note=None, evidence=[])


def _index(root, ref):
    path = local(root, ref['path'])
    if path.stat().st_size > 8 * 1024 * 1024:
        raise ValueError('index exceeds budget')
    rows = [json.loads(line) for line in path.read_text().splitlines() if line.strip()]
    result = {r['sequence']: r for r in rows}
    if len(result) != len(rows):
        raise ValueError('duplicate index sequence')
    return result


def _task(root, recording, index_row, role, partition, weak, frozen=None):
    ref = dict(path=recording + '/' + index_row['metadata'], sha256=index_row['sha256'])
    frame = read_json(verify_reference(root, ref))
    if frame['sequence'] != index_row['sequence']:
        raise ValueError('frame sequence mismatch')
    if frozen is not None:
        if (frozen['frame_metadata'] != index_row['metadata'] or frozen['frame_metadata_sha256'] != ref['sha256']
                or any(frame[k] != frozen[k] for k in ('sequence', 'request', 'image', 'clouds'))):
            raise ValueError('frame differs from frozen split')
    request = frame['request']
    image = dict(path=recording + '/' + frame['image']['path'], sha256=frame['image']['sha256'])
    if request['image_sha256'] != image['sha256']:
        raise ValueError('request image hash mismatch')
    clouds = [dict(path=recording + '/' + c['path'], sha256=c['sha256']) for c in frame['clouds']]
    for asset in [image, *clouds]:
        verify_reference(root, asset)
    return dict(task_id=f'{role}:{frame["sequence"]:08d}:{request["camera"]}', role=role,
                sequence=frame['sequence'], partition=partition, recording=recording,
                identity={k: request[k] for k in IDENTITY},
                received_monotonic=request['received_monotonic'], clock_domain=request['clock_domain'],
                image_size=[request['width'], request['height']], source_frame=ref, image=image,
                clouds=clouds, weak_label_2d=deepcopy(weak), gt_boxes_3d=None, review_3d=unreviewed())


def check_disjoint(tasks):
    """Reject role leakage by acquisition identity, image bytes or cloud bytes."""
    seen = {}
    for task in tasks:
        identity = task['identity']
        keys = [('identity', tuple(identity[k] for k in ('camera', 'serial', 'generation', 'frame_id'))),
                ('request_id', identity['request_id']), ('image', task['image']['sha256'])]
        keys += [('cloud', c['sha256']) for c in task['clouds']]
        for key in keys:
            if key in seen and seen[key] != task['role']:
                raise ValueError('role mixing: shared ' + key[0])
            seen[key] = task['role']


def build_manifest(root, sources=None):
    """Use a pre-fit plan verbatim; do not select frames using model outputs."""
    sources = deepcopy(sources) if sources is not None else {
        k: reference(root, p) for k, p in DEFAULT_SOURCES.items()}
    if set(sources) != set(DEFAULT_SOURCES):
        raise ValueError('source set mismatch')
    paths = {k: verify_reference(root, v) for k, v in sources.items()}
    walking = str(Path(sources['walking_manifest']['path']).parent)
    negative = str(Path(sources['negative_manifest']['path']).parent)
    for name in ('walking', 'negative'):
        if read_json(paths[name + '_manifest'])['status'] != 'complete':
            raise ValueError('recording must be complete')
    split, rois, plan, neg = (read_json(paths[k]) for k in ('split', 'rois', 'calibration_plan', 'negative_plan'))
    if split['manifest_sha256'] != sources['walking_manifest']['sha256']:
        raise ValueError('walking manifest not bound to frozen split')
    if Path(split['recording']).resolve() != local(root, walking):
        raise ValueError('split recording mismatch')
    frames = {f['sequence']: f for f in split['frames']}
    if len(frames) != len(split['frames']) or Counter(f['partition'] for f in frames.values()) != split['counts']:
        raise ValueError('frozen split counts/identities mismatch')
    bounds = split['split']
    if bounds['acquisition_clock'] != 'host_monotonic':
        raise ValueError('unsupported acquisition clock')
    for f in frames.values():
        t = f['request']['received_monotonic']
        partition = ('adjustment' if t < bounds['adjustment_end'] else
                     'embargo' if t < bounds['holdout_start'] else 'holdout')
        if not isinstance(t, (int, float)) or not math.isfinite(t) or f['partition'] != partition:
            raise ValueError('frozen partition/time mismatch')
    roi_rows = rois['frames']
    roi_ids = {r['sequence'] for r in roi_rows}
    if len(roi_rows) != 12 or len(roi_ids) != 12 or rois['ground_truth_3d'] is not False:
        raise ValueError('expected twelve weak 2D ROIs without 3D truth')
    sequences = plan['calibration_sequences']
    if (len(sequences) != 24 or len(set(sequences)) != 24
            or plan['calibration_label_free'] is not True or sequences != sorted(sequences)):
        raise ValueError('expected fixed 24-frame unlabeled calibration plan')
    # Reproduce Main's pre-fit, uniformly spaced eligible-pool index selection.
    roi_clouds = {c['sha256'] for n in roi_ids for c in frames[n]['clouds']}
    roi_images = {frames[n]['image']['sha256'] for n in roi_ids}
    pool = [f for f in split['frames'] if f['partition'] == 'adjustment' and f['sequence'] not in roi_ids
            and len(f['clouds']) == 1 and f['clouds'][0]['sha256'] not in roi_clouds
            and f['image']['sha256'] not in roi_images]
    uniform = [pool[round(i * (len(pool) - 1) / 23)]['sequence'] for i in range(24)] if pool else []
    if sequences != uniform:
        raise ValueError('calibration plan differs from fixed uniform paired-adjustment selection')
    if neg['recording'] != negative or len(neg['rows']) != 12:
        raise ValueError('negative recording/plan size mismatch')
    for role, expected in [('selection', NEGATIVE_SELECTION), ('check', NEGATIVE_CHECK)]:
        if [r['sequence'] for r in neg['rows'] if r['role'] == role] != expected:
            raise ValueError('negative roles differ from fixed plan')
    walking_index = _index(root, sources['walking_index'])
    negative_index = _index(root, sources['negative_index'])
    tasks = []
    for roi in roi_rows:
        f = frames[roi['sequence']]
        if (roi['partition'] != f['partition'] or roi['image_sha256'] != f['image']['sha256']
                or f['partition'] not in ('adjustment', 'holdout')):
            raise ValueError('ROI identity/partition mismatch')
        x1, y1, x2, y2 = roi['bbox_xyxy']
        w, h = roi['original_size']
        if not (0 <= x1 < x2 <= w and 0 <= y1 < y2 <= h):
            raise ValueError('invalid coarse ROI bounds')
        task = _task(root, walking, walking_index[f['sequence']], 'roi_evaluation', f['partition'],
                     dict(kind='coarse_person_roi', annotation=roi), f)
        if task['image_size'] != roi['original_size']:
            raise ValueError('ROI image dimensions mismatch')
        tasks.append(task)
    for n in sequences:
        f = frames[n]
        tasks.append(_task(root, walking, walking_index[n], 'unlabeled_calibration', f['partition'],
                           dict(kind='unlabeled'), f))
    for row in neg['rows']:
        # Even a reviewed source plan is not silently promoted to our review.
        tasks.append(_task(root, negative, negative_index[row['sequence']], 'negative_' + row['role'],
                           'external_negative_' + row['role'],
                           dict(kind='person_presence', presence='unreviewed', review=unreviewed())))
    check_disjoint(tasks)
    calibration = [t for t in tasks if t['role'] == 'unlabeled_calibration']
    if len({c['sha256'] for t in calibration for c in t['clouds']}) != 24:
        raise ValueError('calibration clouds must be distinct')
    # Bind the selected assets to Main's previously hashed plan, not just a list.
    plan_hashes = plan['source_hashes']
    for ref in [sources['walking_manifest'], sources['split'],
                *(r for t in tasks if t['recording'] == walking
                  for r in [t['source_frame'], t['image'], *t['clouds']])]:
        key = str(local(root, ref['path']))
        if plan_hashes.get(key, plan_hashes.get(ref['path'])) != ref['sha256']:
            raise ValueError('asset not hash-bound to calibration plan: ' + ref['path'])
    return dict(schema='bev-adaptation-task-pack', version=1, sources=sources,
                frozen_split=dict(bounds=bounds, counts=split['counts'], holdout_policy=split['holdout_policy']),
                calibration_selection=dict(policy='Main pre-fit uniform eligible paired-frame indices; no model score selection',
                                           sequences=sequences,
                                           acquisition_times=[t['received_monotonic'] for t in calibration]),
                limitations=LIMITATIONS.copy(), tasks=tasks)


def _review_fields(review, status, scope):
    if set(review) != set(unreviewed()) or review['status'] != status or review['scope'] != scope:
        raise ValueError('invalid manual review status/scope')
    if any(not isinstance(review[k], str) or not review[k].strip() for k in ('reviewer', 'reviewed_at', 'note')):
        raise ValueError('manual review requires reviewer, timestamp and note')
    try:
        when = datetime.fromisoformat(review['reviewed_at'].replace('Z', '+00:00'))
        if when.tzinfo is None:
            raise ValueError('timezone required')
    except ValueError as exc:
        raise ValueError('manual review requires timezone-aware timestamp') from exc


def validate_manifest(root, manifest):
    """Validate annotation states AND rebuild immutable tasks from hashed sources."""
    try:
        json.dumps(manifest, allow_nan=False)
        if len(manifest['tasks']) != 48:
            raise ValueError('expected exactly 48 bounded tasks')
        expected = build_manifest(root, manifest['sources'])
        canonical = lambda value: json.dumps(value, sort_keys=True, allow_nan=False)
        if canonical({k: v for k, v in manifest.items() if k != 'tasks'}) != canonical({k: v for k, v in expected.items() if k != 'tasks'}):
            raise ValueError('manifest provenance/selection mismatch')
        check_disjoint(manifest['tasks'])
        for task, frozen in zip(manifest['tasks'], expected['tasks']):
            fixed = deepcopy(task)
            if task['role'].startswith('negative_'):
                weak = task['weak_label_2d']
                if weak != frozen['weak_label_2d']:
                    if set(weak) != {'kind', 'presence', 'review'} or weak['kind'] != 'person_presence' or weak['presence'] != 'absent_in_visible_image':
                        raise ValueError('invalid 2D negative presence label')
                    _review_fields(weak['review'], 'visually_reviewed_empty', 'visible_camera_image_people_only')
                    if weak['review']['evidence'] != [manifest['sources']['negative_contact'], task['image']]:
                        raise ValueError('2D review must bind contact and exact image')
                fixed['weak_label_2d'] = frozen['weak_label_2d']
            boxes, review = task['gt_boxes_3d'], task['review_3d']
            if review == unreviewed():
                if boxes is not None:
                    raise ValueError('unreviewed 3D must be null; [] is not unknown')
            else:
                # This bounded v1 supports explicit manual negatives only. Positive
                # box annotation needs its own coordinate/class schema, never 2D lifting.
                _review_fields(review, 'manually_reviewed_negative', 'full_scene_all_classes_3d')
                if boxes != [] or not task['clouds'] or review['evidence'] != task['clouds']:
                    raise ValueError('manual 3D absence requires [] and review of every exact cloud')
            if task['role'] == 'unlabeled_calibration' and (boxes is not None or review != unreviewed()):
                raise ValueError('calibration must remain unlabeled')
            fixed['gt_boxes_3d'], fixed['review_3d'] = None, unreviewed()
            if canonical(fixed) != canonical(frozen):
                raise ValueError('task provenance or role mismatch: ' + task['task_id'])
    except (KeyError, TypeError, IndexError, AttributeError) as exc:
        raise ValueError('invalid manifest structure: ' + str(exc)) from exc
    return dict(valid=True, task_count=48, roles=dict(Counter(t['role'] for t in manifest['tasks'])),
                unreviewed_3d=sum(t['gt_boxes_3d'] is None for t in manifest['tasks']),
                reviewed_empty_2d=sum(t['weak_label_2d'].get('presence') == 'absent_in_visible_image' for t in manifest['tasks']))


def mark_visible_empty(manifest, reviewer, reviewed_at, note):
    """Explicit caller attestation AFTER inspecting all twelve specified views.

This records image-only person absence, never [] for gt_boxes_3d.
"""
    result = deepcopy(manifest)
    for task in result['tasks']:
        if task['role'].startswith('negative_'):
            review = dict(status='visually_reviewed_empty', reviewer=reviewer, reviewed_at=reviewed_at,
                          scope='visible_camera_image_people_only', note=note,
                          evidence=[result['sources']['negative_contact'], task['image']])
            _review_fields(review, 'visually_reviewed_empty', 'visible_camera_image_people_only')
            task['weak_label_2d'] = dict(kind='person_presence', presence='absent_in_visible_image', review=review)
    return result


def supervised_export(root, manifest, task_ids=None):
    """Return evaluation references only, refusing any requested unreviewed 3D.

Default: all non-calibration tasks. Explicit IDs allow a reviewed subset, but
never skip an unreviewed requested task, coerce null to [], or export training.
"""
    validate_manifest(root, manifest)
    ids = task_ids if task_ids is not None else [t['task_id'] for t in manifest['tasks'] if t['role'] != 'unlabeled_calibration']
    if not ids or len(set(ids)) != len(ids):
        raise ValueError('explicit nonempty unique task selection required')
    by_id = {t['task_id']: t for t in manifest['tasks']}
    if any(n not in by_id for n in ids):
        raise ValueError('unknown task id')
    selected = [by_id[n] for n in ids]
    if any(t['role'] == 'unlabeled_calibration' for t in selected):
        raise ValueError('calibration role cannot enter supervised export')
    if any(t['gt_boxes_3d'] is None or t['review_3d']['status'] == 'unreviewed' for t in selected):
        raise ValueError('supervised export refuses unreviewed 3D; 2D absence/ROIs are insufficient')
    return dict(schema='bev-reviewed-3d-evaluation', version=1, purpose='evaluation_only', tasks=deepcopy(selected))


def manifest_schema():
    """Portable shape schema. Python validation is mandatory for source/role checks."""
    ref = dict(type='object', required=['path', 'sha256'], additionalProperties=False,
               properties=dict(path=dict(type='string', pattern=r'^(?!/)(?!.*(?:^|/)\.\.(?:/|$)).+'),
                               sha256=dict(type='string', pattern='^[0-9a-f]{64}$')))
    def reviewed_schema(status, scope):
        return dict(type='object', required=list(unreviewed()), additionalProperties=False,
                    properties=dict(status=dict(const=status), scope=dict(const=scope),
                                    reviewer=dict(type='string', minLength=1),
                                    reviewed_at=dict(type='string', format='date-time'),
                                    note=dict(type='string', minLength=1),
                                    evidence=dict(type='array', minItems=1, items={'$ref': '#/$defs/reference'})))
    review = dict(oneOf=[dict(const=unreviewed()),
                         reviewed_schema('manually_reviewed_negative', 'full_scene_all_classes_3d')])
    weak = dict(oneOf=[dict(const=dict(kind='unlabeled')),
                       dict(type='object', required=['kind', 'annotation'], additionalProperties=False,
                            properties=dict(kind=dict(const='coarse_person_roi'), annotation=dict(type='object'))),
                       dict(type='object', required=['kind', 'presence', 'review'], additionalProperties=False,
                            properties=dict(kind=dict(const='person_presence'),
                                            presence=dict(const='unreviewed'), review=dict(const=unreviewed()))),
                       dict(type='object', required=['kind', 'presence', 'review'], additionalProperties=False,
                            properties=dict(kind=dict(const='person_presence'),
                                            presence=dict(const='absent_in_visible_image'),
                                            review=reviewed_schema('visually_reviewed_empty', 'visible_camera_image_people_only')))])
    properties = dict(task_id=dict(type='string'), role=dict(enum=list(ROLES)), sequence=dict(type='integer'),
                      partition=dict(enum=['adjustment', 'holdout', 'external_negative_selection', 'external_negative_check']),
                      recording=dict(type='string'), identity=dict(type='object', required=list(IDENTITY)),
                      received_monotonic=dict(type='number'), clock_domain=dict(const='host_monotonic'),
                      image_size=dict(type='array', minItems=2, maxItems=2, items=dict(type='integer', minimum=1)),
                      source_frame={'$ref': '#/$defs/reference'}, image={'$ref': '#/$defs/reference'},
                      clouds=dict(type='array', items={'$ref': '#/$defs/reference'}), weak_label_2d=weak,
                      gt_boxes_3d=dict(type=['null', 'array'], maxItems=0), review_3d={'$ref': '#/$defs/review'})
    unreviewed_condition = dict(properties=dict(review_3d=dict(properties=dict(status=dict(const='unreviewed')))))
    task = dict(type='object', additionalProperties=False, required=list(properties), properties=properties,
                allOf=[{'if': unreviewed_condition, 'then': {'properties': {'gt_boxes_3d': {'type': 'null'}}},
                        'else': {'properties': {'gt_boxes_3d': {'type': 'array', 'maxItems': 0},
                                                'review_3d': {'properties': {'status': {'const': 'manually_reviewed_negative'},
                                                                            'scope': {'const': 'full_scene_all_classes_3d'}}}}}}])
    top = dict(schema=dict(const='bev-adaptation-task-pack'), version=dict(const=1),
               sources=dict(type='object', required=list(DEFAULT_SOURCES), additionalProperties=False,
                            properties={k: {'$ref': '#/$defs/reference'} for k in DEFAULT_SOURCES}),
               frozen_split=dict(type='object'), calibration_selection=dict(type='object'),
               limitations=dict(type='array', items=dict(type='string')),
               tasks=dict(type='array', minItems=48, maxItems=48, items={'$ref': '#/$defs/task'}))
    return {'$schema': 'https://json-schema.org/draft/2020-12/schema', 'type': 'object',
            '$comment': 'Run validate_manifest for source hashes, role disjointness, exact frozen selection and review evidence.',
            'required': list(top), 'additionalProperties': False, 'properties': top,
            '$defs': dict(reference=ref, review=review, task=task)}


def new_output(root, output):
    root = Path(root).resolve()
    path = Path(output)
    path = (root / path).resolve() if not path.is_absolute() else path.resolve()
    allowed = local(root, 'data/bev/adaptation')
    if allowed != root / 'data/bev/adaptation':
        raise ValueError('adaptation output directory must not redirect through symlinks')
    if path == allowed or not path.is_relative_to(allowed):
        raise ValueError('output must be NEW below data/bev/adaptation')
    return path


def write_new_json(path, value):
    with Path(path).open('x') as stream:
        stream.write(json.dumps(value, indent=2, allow_nan=False) + '\n')


def _contact(root, manifest, path):
    # Optional host-venv dependencies, only imported for a derivative thumbnail.
    import cv2
    import numpy as np
    cells = []
    for task in manifest['tasks']:
        if not task['role'].startswith('negative_'):
            continue
        raw = np.load(verify_reference(root, task['image']), mmap_mode='r', allow_pickle=False)
        if raw.shape != (task['image_size'][1], task['image_size'][0], 3) or raw.dtype != np.uint8:
            raise ValueError('unexpected recorded BGR image shape/dtype')
        cell = cv2.resize(raw, (960, 600), interpolation=cv2.INTER_AREA)
        cv2.putText(cell, f'{task["sequence"]} {task["role"]} | 2D only; 3D unreviewed',
                    (12, 28), cv2.FONT_HERSHEY_SIMPLEX, .65, (0, 255, 255), 2)
        cells.append(cell)
    canvas = np.concatenate([np.concatenate(cells[i:i+3], axis=1) for i in range(0, 12, 3)], axis=0)
    ok, encoded = cv2.imencode('.jpg', canvas, [cv2.IMWRITE_JPEG_QUALITY, 92])
    if not ok:
        raise ValueError('contact encode failed')
    with Path(path).open('xb') as stream:
        stream.write(encoded.tobytes())


def prepare_pack(root, output, *, reviewer=None, reviewed_at=None, note=None, contact=False):
    output = new_output(root, output)
    if output.exists():
        raise FileExistsError(output)
    manifest = build_manifest(root)
    if any(x is not None for x in (reviewer, reviewed_at, note)):
        manifest = mark_visible_empty(manifest, reviewer, reviewed_at, note)
    report = validate_manifest(root, manifest)
    output.mkdir(parents=True, exist_ok=False)
    write_new_json(output / 'manifest.json', manifest)
    write_new_json(output / 'manifest.schema.json', manifest_schema())
    write_new_json(output / 'validation.json', report)
    if contact:
        _contact(root, manifest, output / 'negative-review-contact.jpg')
    instructions = '''Reference-only CPU task pack; no raw images/clouds copied, no inference performed.
manifest.schema.json checks shape; scripts/bev/prepare_adaptation_data.py validate checks source hashes and frozen roles too.
Use manifest.tasks filtered by role=unlabeled_calibration for the exact 24 plan entries.
negative_selection is for candidate selection; negative_check and historical holdout are checks, never tuning inputs.
Image-only review means no visible people in those twelve views, not full-scene/all-class 3D absence.
Every initial gt_boxes_3d is null and review_3d is unreviewed, including negatives.
Supervised export intentionally refuses this pack until the requested tasks have actual manual full-scene 3D review.
Version 1 only supports a manually reviewed negative []: reviewer, timezone-aware reviewed_at, note,
scope=full_scene_all_classes_3d, status=manually_reviewed_negative, and evidence equal to all exact task.clouds.
That attestation must follow actual review of all cloud content/classes, including out-of-camera regions.
Positive 3D boxes require a future coordinate/class schema; never invent or lift them from the coarse ROIs.
Calibration tasks must stay unlabeled; supervised exports are evaluation-only.
Create annotation revisions as NEW packs/files; source recording/split/ROI/plan files remain untouched.
Source hash drift (including an edited upstream plan) intentionally invalidates validation.
Hashes detect byte changes; review receipts record accountability, not proof that an annotator actually reviewed a scene.
'''
    (output / 'README.txt').write_text(instructions)
    checksums = {p.name: sha256(p) for p in sorted(output.iterdir()) if p.is_file()}
    write_new_json(output / 'checksums.json', checksums)
    return output, report
