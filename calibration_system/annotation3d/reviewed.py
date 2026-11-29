"""Import only explicit, unchanged, limited-scope human review receipts."""
from datetime import datetime
import hashlib
import json
from pathlib import Path

import numpy as np

from .dataset import ROOT,read,write,sha,local,output_session,verify_plan,verify_sources


def source_fingerprint(refs):
    encoded=(json.dumps(refs,ensure_ascii=False,sort_keys=True,indent=2,allow_nan=False)+'\n').encode()
    return hashlib.sha256(encoded).hexdigest()


def from_psr(value):
    if not isinstance(value,list)or len(value)>2048:raise ValueError('invalid edited labels')
    objects=[];ids=set()
    for obj in value:
        if obj['obj_type']not in ('Pedestrian','Car'):raise ValueError('review scope only person/car')
        track=str(obj['obj_id'])
        if not track or track in ids:raise ValueError('duplicate or empty track id')
        ids.add(track);psr=obj['psr']
        pos=np.array([psr['position'][k]for k in 'xyz'],float)
        size=np.array([psr['scale'][k]for k in 'xyz'],float)
        rotation=np.array([psr['rotation'][k]for k in 'xyz'],float)
        if not np.isfinite(np.r_[pos,size,rotation]).all()or np.any(size<=0):raise ValueError('invalid metric edited box')
        if np.any(abs(rotation[:2])>1e-5):raise ValueError('roll/pitch labels need explicit 9DoF conversion; not silently discarded')
        objects.append(dict(id=track,track_id=track,class_name=obj['obj_type'],
            box=[float(pos[0]),float(pos[1]),float(pos[2]-size[2]/2),*size.tolist(),float(rotation[2])],
            score=None,score_kind='human_annotation_not_detector_score',source='human_reviewed',
            review_status='reviewed',human_verified=True,full_scene_3d_verified=False))
    return objects


def check_receipt(session,task,ledger,entry):
    session=output_session(session)
    if ledger.get('schema')!='agps-annotation3d-reviews-v1':raise ValueError('review ledger schema mismatch')
    if (entry.get('scene')!=task['scene']or entry.get('frame')!=task['frame_id']
        or entry.get('review_status')!='reviewed'or entry.get('human_verified')is not True
        or entry.get('full_scene_3d_verified')is not False or entry.get('scope')!='cam1_front_person_car'
        or entry.get('exhaustive_within_scope')is not True or entry.get('action')!='explicit_frame_review_button'
        or not isinstance(entry.get('reviewer'),str)or not entry['reviewer'].strip()):
        raise ValueError('explicit limited-scope human review required')
    datetime.fromisoformat(entry['reviewed_at'].replace('Z','+00:00'))
    root=local(ledger['output_root'])
    if root!=session/'annotations/edited':raise ValueError('edited labels must belong to this annotation session')
    relative=Path(entry['label_path']);p=(root/relative).resolve()
    if relative.is_absolute()or '..'in relative.parts or not p.is_relative_to(root)or p.is_symlink():raise ValueError('edited label escapes output')
    if relative.as_posix()!=f'{task["scene"]}/{task["frame_id"]}.json':raise ValueError('edited frame identity mismatch')
    if sha(p)!=entry['label_sha256']:raise ValueError('label changed after review')
    refs=entry['source_files']
    expected={f'viewer/data/{task["scene"]}/lidar/{task["frame_id"]}.pcd',
              f'viewer/data/{task["scene"]}/camera/CAM01/{task["frame_id"]}.png',
              f'viewer/data/{task["scene"]}/calib/camera/CAM01.json',
              f'viewer/data/{task["scene"]}/label/{task["frame_id"]}.json'}
    expected={str((session/r).relative_to(ROOT))for r in expected}
    if len(refs)!=len(expected)or{r['path']for r in refs}!=expected:raise ValueError('review source coverage differs')
    if source_fingerprint(refs)!=entry['source_fingerprint']:raise ValueError('review source fingerprint differs')
    assets=read(session/'source_assets.json')
    if assets.get('source_plan_sha256')!=sha(session/'plan.json'):
        raise ValueError('source asset seal plan differs')
    for ref in refs:
        if assets.get('files',{}).get(ref['path'])!=ref['sha256']:
            raise ValueError('review source differs from sealed annotation export')
        if sha(local(ref['path']))!=ref['sha256']:raise ValueError('source changed after review')
    verify_sources(task)
    return from_psr(read(p))


def collect_reviewed(session):
    session=output_session(session);plan=read(session/'plan.json');verify_plan(plan)
    p=session/'reviews.json'
    ledger=read(p)if p.exists()else dict(schema='agps-annotation3d-reviews-v1',frames={})
    valid=[];invalid=[]
    for task in plan['tasks']:
        entry=ledger.get('frames',{}).get(f'{task["scene"]}/{task["frame_id"]}')
        if entry is None:continue
        try:
            objects=check_receipt(session,task,ledger,entry)
            valid.append(dict(frame_id=task['frame_id'],timestamp=task['timestamp'],scene=task['scene'],
                partition=task['partition'],scope=plan['scope'],review_status='reviewed',
                human_verified_within_scope=True,full_scene_3d_verified=False,
                source=task,objects=objects,review=entry))
        except (OSError,ValueError,KeyError,TypeError)as e:
            invalid.append(dict(frame_id=task['frame_id'],reason=str(e)))
    return plan,valid,invalid


def export_reviewed(session):
    session=output_session(session);plan,frames,invalid=collect_reviewed(session)
    result=dict(schema='agps-annotation3d-reviewed-dataset-v1',frames=frames,invalid_reviews=invalid,
        pending_frames=len(plan['tasks'])-len(frames),reviewed_frames=len(frames),
        scope=plan['scope'],full_scene_3d_verified=False,training_performed=False,
        empty_labels_are_negative_only_within_reviewed_front_scope=True,
        target_loader_adapter_required=True,
        split_policy='preserve historical partitions; embargo excluded; historical holdout already seen; review_only not training by default',
        source_plan_sha256=sha(session/'plan.json'))
    # Versioned receipts preserve earlier curated exports as reviews evolve.
    version=hashlib.sha256(json.dumps([f['review']for f in frames],sort_keys=True).encode()).hexdigest()[:12]
    path=session/'curated'/version/'dataset.json'
    if not path.exists():write(path,result)
    return result,path
