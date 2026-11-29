#!/usr/bin/env python3
"""Read-only model teachers; write only isolated, unreviewed offline predictions."""
import argparse
from dataclasses import replace
import json
from pathlib import Path
import sys
import time

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT))


def idle():
    """Yield the GPU if the operator starts either online BEV scheme."""
    for name in ('bev','bevfusion'):
        p=ROOT/f'data/{name}/runtime'
        c=json.loads((p/'control.json').read_text())
        s=json.loads((p/'status.json').read_text())
        if c.get('enabled')or s.get('models_loaded')or time.monotonic()-s['published_monotonic']>8:
            raise RuntimeError('online_BE V_not_idle'.replace(' ', '')+':'+name)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--plan',required=True,type=Path)
    p.add_argument('--teacher',choices=['bevfusion_l','custom_cl'],required=True)
    p.add_argument('--limit',type=int)
    a=p.parse_args()
    from scripts.bev.worker import configure_cpu_environment
    budget=configure_cpu_environment()
    import torch
    import numpy as np
    from calibration_system.annotation3d.dataset import read,write,verify_plan,verify_sources,sha
    from calibration_system.bev.adapters import Inputs
    torch.set_num_threads(int(budget['BEV_TORCH_THREADS']));torch.set_num_interop_threads(1)
    plan=read(a.plan);verify_plan(plan);idle()
    if a.teacher=='bevfusion_l':
        from calibration_system.bevfusion.config import BevFusionConfig
        from calibration_system.bevfusion.geometry import FusionGeometry
        from calibration_system.bevfusion.backend import OfficialBackend
        cfg=BevFusionConfig.from_file(ROOT/'deploy/bevfusion/configs/frontend.json')
        geometry=FusionGeometry(cfg);backend=OfficialBackend(cfg,'L')
        model_dir='bevfusion'
    else:
        from calibration_system.bev.config import BevConfig
        from calibration_system.bev.geometry import Geometry
        from calibration_system.bev.backend import BundleBackend,prepare_frame
        cfg=replace(BevConfig.from_file(ROOT/'deploy/bev_lcl/configs/front_lcl.json'),model_adapter_manifest=None)
        geometry=Geometry(cfg);backend=BundleBackend(cfg,'CL');model_dir='bev'
    out=ROOT/f'data/{model_dir}/runtime/annotation3d-{plan["session"]}'
    out.mkdir(exist_ok=True)
    summary=dict(schema='agps-annotation3d-teacher-run-v1',teacher=a.teacher,completed=False,
        plan_sha256=sha(a.plan),ground_truth=False,training_performed=False,
        weak_2d_adapter_used=False,coverage=backend.coverage,records=[],errors=[])
    try:
        for task in plan['tasks'][:a.limit]:
            idle();verify_sources(task)
            destination=out/(task['frame_id']+'.json')
            if destination.exists():
                old=read(destination)
                if old['source_metadata_sha256']!=task['metadata_sha256']or old['plan_sha256']!=summary['plan_sha256']:
                    raise ValueError('existing offline prediction binding mismatch')
                summary['records'].append(dict(frame_id=task['frame_id'],cached=True));continue
            try:
                reader=Inputs(replace(cfg,recording_root=str(ROOT/task['recording'])),time.monotonic)
                frame=reader.recorded(task['metadata']);geometry.validate_inputs(frame.request,frame.metadata)
                begin=time.perf_counter()
                if a.teacher=='bevfusion_l':
                    points=geometry.prepare(np.column_stack((frame.xyz,frame.intensity)))
                    prediction=backend.predict(points)
                else:
                    prepared=prepare_frame(frame,geometry,'CL');prediction=backend.predict(prepared,frame,geometry)
                row=dict(schema='agps-annotation3d-prediction-v1',frame_id=task['frame_id'],teacher=a.teacher,
                    source_metadata_sha256=task['metadata_sha256'],plan_sha256=summary['plan_sha256'],
                    image_sha256=task['image_sha256'],cloud_sha256=task['cloud_sha256'],
                    geometry=geometry.provenance(),prediction=prediction,ground_truth=False,
                    input_points=len(frame.xyz),elapsed_ms=(time.perf_counter()-begin)*1000)
                write(destination,row);summary['records'].append(dict(frame_id=task['frame_id'],elapsed_ms=row['elapsed_ms']))
                print(json.dumps(dict(teacher=a.teacher,completed=len(summary['records']),total=min(a.limit or len(plan['tasks']),len(plan['tasks'])),frame=task['frame_id'])),flush=True)
            except (ValueError,FileNotFoundError)as e:
                summary['errors'].append(dict(frame_id=task['frame_id'],error=str(e)))
        summary['completed']=not summary['errors']
        verify_plan(plan)
    finally:
        backend.close();write(out/'summary.json',summary)
    if summary['errors']:raise SystemExit(2)


if __name__=='__main__':main()
