#!/usr/bin/env python3
"""Offline 3D annotation session management. Never changes online configuration."""
import argparse
from pathlib import Path
import sys

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT))


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('action',choices=['plan','seal-predictions','export','status','import-reviewed','propagate-reviewed'])
    p.add_argument('--session',type=Path,default=ROOT/'data/annotation3d/sessions/lab_cam1_at128_20261110_01')
    a=p.parse_args()
    from calibration_system.annotation3d.dataset import read,write,output_session,build_plan
    s=output_session(a.session)
    if a.action=='plan':print(build_plan(s)['counts'])
    elif a.action=='seal-predictions':
        from calibration_system.annotation3d.export import seal_predictions
        seal_predictions(s);print('teacher predictions sealed; no labels approved')
    elif a.action=='export':
        from calibration_system.annotation3d.export import build_export
        value=build_export(s);print({k:v for k,v in value.items()if k!='records'})
    elif a.action in ('import-reviewed','status'):
        from calibration_system.annotation3d.reviewed import export_reviewed
        value,path=export_reviewed(s)
        print(dict(reviewed=value['reviewed_frames'],pending=value['pending_frames'],invalid=value['invalid_reviews'],manifest=str(path),training_performed=False))
    else:
        from calibration_system.annotation3d.reviewed import collect_reviewed
        from calibration_system.annotation3d.tracking import generate_interpolation_proposals
        plan,reviewed,invalid=collect_reviewed(s)
        if invalid:raise ValueError('review receipts changed; resolve them first')
        by_id={f['frame_id']:f for f in reviewed};groups={};result=[]
        for t in plan['tasks']:
            value=by_id.get(t['frame_id'])or read(s/'annotations/auto'/(t['frame_id']+'.json'))
            groups.setdefault(t['scene'],[]).append(value)
        for frames in groups.values():
            propagated=generate_interpolation_proposals(frames)
            for old,new in zip(frames,propagated):
                ids={o['id']for o in old['objects']}
                added=[o for o in new['objects']if o['id']not in ids]
                if added:result.append(dict(frame_id=new['frame_id'],objects=added,review_status='unreviewed'))
        write(s/'annotations/propagated/suggestions.json',dict(frames=result,ground_truth=False,requires_review=True,existing_labels_not_overwritten=True))
        print(dict(interpolated_frames=len(result),reviewed_keyframes=len(reviewed),all_new_suggestions_unreviewed=True))


if __name__=='__main__':main()
