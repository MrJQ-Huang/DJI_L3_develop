"""Reference-only annotation plans; original recordings remain immutable."""
from collections import Counter
import hashlib
import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
WALKING = 'data/bev/recordings/walking__present__operator-walking-20261105__20261105T114821.903127Z__0656da0a'
NEGATIVE = 'data/bev/field-sessions/standing__unknown__cam1-person-missing-20261109__20261109T082100.931717Z__84231344'
SHORT = 'data/bev/recordings/unknown__unknown__bev-live-trial__20261105T102745.215942Z__f7d87701'


def sha(path):
    digest = hashlib.sha256()
    with Path(path).open('rb') as f:
        for b in iter(lambda: f.read(1024 * 1024), b''):
            digest.update(b)
    return digest.hexdigest()


def read(path):
    return json.loads(Path(path).read_text())


def write(path, value):
    """Own new annotation outputs only; callers never pass source paths."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix(path.suffix + '.tmp')
    temporary.write_text(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False))
    temporary.replace(path)


def local(relative):
    p = (ROOT / relative).resolve()
    if Path(relative).is_absolute() or '..' in Path(relative).parts or not p.is_relative_to(ROOT):
        raise ValueError('expected repo-relative local input')
    return p


def output_session(path):
    path = Path(path).resolve()
    if not path.is_relative_to(ROOT / 'data/annotation3d/sessions'):
        raise ValueError('annotation session must be under data/annotation3d/sessions')
    return path


def verify_sources(task):
    """Check metadata/index identity before the existing bounded reader checks bytes."""
    path = local(task['recording']) / task['metadata']
    if sha(path) != task['metadata_sha256']:
        raise ValueError('recording metadata changed: ' + task['frame_id'])
    return path


def build_plan(session):
    session = output_session(session)
    if (session / 'plan.json').exists():
        raise FileExistsError('existing annotation plan is immutable; use a new session')
    split_path = ROOT / 'data/bev/verification/walking-analysis/completed-clip-v2/temporal-split.json'
    split = read(split_path)
    parts = {f['sequence']: f for f in split['frames']}
    dependencies = [split_path, ROOT / 'deploy/bevfusion/configs/frontend.json',
                    ROOT / 'deploy/bev_lcl/configs/front_lcl.json',
                    ROOT / 'data/bevfusion/geometry/at128_trial/profile.json',
                    ROOT / 'data/bev/geometry/front_at128_trial/profile.json']
    from calibration_system.bevfusion.config import BevFusionConfig
    cfg = BevFusionConfig.from_file(ROOT / 'deploy/bevfusion/configs/frontend.json')
    from calibration_system.bevfusion.geometry import FusionGeometry
    geometry = FusionGeometry(cfg)
    dependencies.append(Path(cfg.calibration_session) / 'session.json')
    plan = dict(schema='agps-annotation3d-plan-v1', version=1, session=session.name,
        ground_truth_3d=False, training_performed=False, scope='cam1_front_person_car',
        geometry=geometry.provenance(), canonical_box_format='x,y,z_bottom,dx,dy,dz,yaw',
        units='meters,radians', axes='x_forward_y_left_z_up',
        sampling='all metadata-eligible saved pairs; sampled historical data, not continuous video',
        proposal_threshold=.25, online_display_threshold_unchanged=.30,
        thresholds_are_annotation_candidates_not_accuracy=True,
        train_validation_policy='preserve historical acquisition partitions; no new independent holdout',
        teacher_policy='BEVFusion L + original frozen custom CL, without weak-2D adapted head; YOLO image assistance',
        sources=[], tasks=[], rejected=[])
    for name, recording in [('walking', WALKING), ('camera_absence_review', NEGATIVE), ('trial', SHORT)]:
        folder = local(recording)
        if not folder.exists():
            continue
        manifest = folder / 'manifest.json'
        dependencies.append(manifest)
        plan['sources'].append(dict(name=name, recording=recording,
            scenario=read(manifest).get('scenario'), presence_verified=False))
        for meta in sorted((folder / 'frames').glob('*.json')):
            f = read(meta)
            reason = None
            request = f.get('request', {})
            clouds = [c for c in f.get('clouds', []) if c.get('metadata', {}).get('lidar_id') == 'AT128']
            if request.get('camera') != 'cam1' or request.get('serial') != geometry.camera.serial:
                reason = 'camera_identity_mismatch'
            elif (request.get('width'), request.get('height')) != (geometry.camera.width, geometry.camera.height):
                reason = 'camera_geometry_mismatch'
            elif len(clouds) != 1:
                reason = 'missing_or_ambiguous_complete_AT128_cloud'
            else:
                c = clouds[0]['metadata']
                try:
                    geometry.validate_inputs(request, c)
                    delta = abs(c['timestamp'] - request['received_monotonic']) + c.get('timestamp_uncertainty_s', 0)
                    if not math.isfinite(delta) or delta > cfg.max_time_delta_s or c['clock_domain'] != request['clock_domain']:
                        reason = 'pairing_outside_original_100ms_gate'
                    elif c.get('full_resolution') is not True or c.get('unit') != 'm':
                        reason = 'not_full_metric_cloud'
                except (KeyError, ValueError) as e:
                    reason = 'invalid_identity_or_clock:' + str(e)
            if reason:
                plan['rejected'].append(dict(recording=recording, metadata=str(meta.relative_to(folder)), reason=reason))
                continue
            sequence = f['sequence']
            part = 'review_only'
            if name == 'walking':
                old = parts.get(sequence)
                if old is None or old['frame_metadata_sha256'] != sha(meta):
                    raise ValueError('historical partition metadata changed')
                part = 'historical_' + old['partition']
            frame_id = f'{name}_cam1_AT128_{sequence:06d}'
            plan['tasks'].append(dict(frame_id=frame_id, sequence=sequence, recording=recording,
                metadata=str(meta.relative_to(folder)), metadata_sha256=sha(meta),
                scene=f'{name}_{part}', partition=part,
                timestamp=request['received_monotonic'], image_sha256=f['image']['sha256'],
                cloud_sha256=clouds[0]['sha256'], camera_serial=request['serial'],
                lidar_serial=clouds[0]['metadata']['serial'], full_point_count=clouds[0]['metadata'].get('point_count'),
                pair_delta_s=delta, review_status='unreviewed', exhaustive_3d=False))
    plan['tasks'].sort(key=lambda t: (t['scene'], t['timestamp'], t['frame_id']))
    plan['dependencies'] = [dict(path=str(p.relative_to(ROOT)), sha256=sha(p)) for p in dependencies]
    plan['counts'] = dict(eligible=len(plan['tasks']), rejected=len(plan['rejected']),
                         partitions=dict(Counter(t['partition'] for t in plan['tasks'])))
    write(session / 'plan.json', plan)
    return plan


def verify_plan(plan):
    for ref in plan['dependencies']:
        if sha(local(ref['path'])) != ref['sha256']:
            raise ValueError('annotation input binding changed: ' + ref['path'])
    if plan.get('ground_truth_3d') is not False or plan.get('training_performed') is not False:
        raise ValueError('automatic task is not training or ground truth')
    return True
