#!/usr/bin/env python3
"""Explicit offline hard-negative plan/gradient check/fit; never activates a model."""
import argparse
from dataclasses import replace
import fcntl
import hashlib
import json
from pathlib import Path
import re
import sys
import time

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT))


def fingerprint(dataset):
    files={str(Path(k).relative_to(ROOT)):v for k,v in dataset['source_hashes'].items()}
    value=dict(files=files,frames=dataset['frames'],scope=dataset['scope'],
               thresholds=dataset['supervision_thresholds'],protection=dataset['negative_protection'],
               supervision=dataset.get('supervision_policy','hard-negative'))
    return hashlib.sha256(json.dumps(value,sort_keys=True,allow_nan=False).encode()).hexdigest()


def proposal_metrics(cache,weight=None,bias=None,threshold=.30):
    import numpy as np
    if weight is None:logits=cache['base_logits']
    else:logits=cache['features']@weight+float(bias[0])
    scores=1/(1+np.exp(-np.clip(logits,-80,80)))*cache['query_heatmap']
    scores=np.where(cache['query_labels']==8,scores,0.)
    positive=(cache['targets']==1)&(cache['query_labels']==8)
    negative=(cache['targets']==0)&(cache['query_labels']==8)
    return dict(evaluation_scope='explicit_reviewed_positive_and_rejected_native_queries_only_not_full_scene_AP',
        positive_queries=int(positive.sum()),negative_queries=int(negative.sum()),
        positive_above_display_threshold=int((scores[positive]>=threshold).sum()),
        negative_above_display_threshold=int((scores[negative]>=threshold).sum()),
        positive_scores=scores[positive].tolist(),negative_scores=scores[negative].tolist(),threshold=threshold)


def person_metrics(cache,row,weight=None,bias=None,threshold=.30):
    """Known-person coverage and unknown-score drift; never background accuracy."""
    import numpy as np
    from calibration_system.bevfusion.adaptation.data import pairwise_iou_3d, POSITIVE_IOU
    logits=cache['base_logits']if weight is None else cache['features']@weight+float(bias[0])
    score=1/(1+np.exp(-np.clip(logits,-80,80)))*cache['query_heatmap']
    base=1/(1+np.exp(-np.clip(cache['base_logits'],-80,80)))*cache['query_heatmap']
    ped=cache['query_labels']==8
    match=(pairwise_iou_3d(cache['boxes'],row['positive_boxes'])>=POSITIVE_IOU)&ped[:,None]
    unknown=ped&(cache['targets']<0)
    return dict(scope='confirmed_person_objects_only_not_scene_recall_or_precision',
        confirmed_persons=len(row['positive_boxes']),
        confirmed_persons_with_native_ped_query=int(match.any(axis=0).sum()),
        confirmed_persons_above_display_threshold=int((match&(score>=threshold)[:,None]).any(axis=0).sum()),
        confirmed_persons_reachable_by_row_only_at_threshold=int((match&(cache['query_heatmap']>=threshold)[:,None]).any(axis=0).sum()),
        unapproved_ped_queries=int(unknown.sum()),
        unapproved_score_drift_max=float(np.max(abs(score[unknown]-base[unknown])))if unknown.any()else 0.,
        unapproved_queries_newly_above_threshold=int((unknown&(score>=threshold)&(base<threshold)).sum()),
        unapproved_regions_are_negative_gt=False,background_precision_assessed=False,threshold=threshold)


def execute(action,session,run_name,supervision='hard-negative'):
    from calibration_system.annotation3d.dataset import read,write,sha
    from calibration_system.bevfusion.adaptation.data import prepare_dataset,assign_supervision
    if supervision not in ('hard-negative','person-positive'):raise ValueError('unknown supervision policy')
    if supervision=='person-positive':
        from calibration_system.bevfusion.adaptation.person_data import prepare_dataset
    dataset=prepare_dataset(session);identity=fingerprint(dataset)
    settings=read(ROOT/'deploy/bevfusion/configs'/('person_positive.json'if supervision=='person-positive'else'hard_negative.json'))
    if supervision=='person-positive'and settings.get('supervision_policy')!=supervision:
        raise ValueError('person-positive policy differs from configuration')
    if (settings.get('version')!=1 or settings.get('automatic_deployment')is not False
        or settings.get('changes_geometry')is not False
        or settings.get('historical_validation_is_independent')is not False
        or settings.get('training_min_reviewed_frames')!=dataset['readiness']['minimum_training_frames']
        or settings.get('historical_validation_min_reviewed_frames')!=dataset['readiness']['minimum_historical_validation_frames']):
        raise ValueError('fixed hard-negative scope/readiness policy differs from configuration')
    if action=='plan':
        p=ROOT/'data/bevfusion/verification/adaptation-20261110'/f'plan-{identity[:12]}.json'
        if not p.exists():write(p,dict(dataset=dataset,identity=identity,settings=settings,model_changed=False))
        print(json.dumps(dict(counts=dataset['counts'],readiness=dataset['readiness'],plan=str(p)),ensure_ascii=False));return 0
    if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_-]{0,90}',run_name):raise ValueError('invalid isolated run name')
    out=ROOT/'data/bevfusion/runtime/adaptation-runs'/run_name;out.mkdir(parents=True,exist_ok=False)
    report=dict(schema='agps-bevfusion-reviewed-hard-negative-run-v1',action=action,supervision_policy=supervision,completed=False,
        dataset_identity=identity,counts=dataset['counts'],readiness=dataset['readiness'],
        deployment_allowed=False,automatic_deployment=False,original_weights_overwritten=False,
        independent_accuracy_accepted=False,settings=settings,records=[])
    report['source_code_sha256']={str(p.relative_to(ROOT)):sha(p)for p in [Path(__file__),
        ROOT/'calibration_system/bevfusion/adaptation/data.py',ROOT/'calibration_system/bevfusion/adaptation/head.py']}
    if supervision=='person-positive':
        for p in [ROOT/'calibration_system/bevfusion/adaptation/person_data.py',ROOT/'calibration_system/annotation3d/person_review.py']:
            report['source_code_sha256'][str(p.relative_to(ROOT))]=sha(p)
    write(out/'dataset.json',dataset)
    if (action=='fit'and not dataset['ready_for_fit'])or(action=='diagnostic'and not dataset['diagnostic_ready']):
        report.update(state='needs_reviewed_labels',reason=dataset['readiness']['reason'],training_performed=False)
        write(out/'summary.json',report)
        print(json.dumps(dict(state=report['state'],counts=report['counts'],reason=report['reason']),ensure_ascii=False));return 2
    # Heavy imports only after data eligibility. Source/config/control files are never written.
    from scripts.bev.worker import configure_cpu_environment
    budget=configure_cpu_environment()
    import numpy as np
    import torch
    torch.set_num_threads(int(budget['BEV_TORCH_THREADS']));torch.set_num_interop_threads(1)
    torch.manual_seed(settings['seed'])
    from scripts.annotation3d.infer_3d import idle
    from calibration_system.bevfusion.backend import OfficialBackend
    from calibration_system.bevfusion.config import BevFusionConfig
    from calibration_system.bevfusion.geometry import FusionGeometry
    from calibration_system.bev.adapters import Inputs
    from calibration_system.bevfusion.adaptation.head import QueryTap,train_row,apply_row,model_hashes,classifier
    cfg=BevFusionConfig.from_file(ROOT/'deploy/bevfusion/configs/frontend.json')
    idle();geometry=FusionGeometry(cfg);backend=OfficialBackend(cfg,'L');tap=None
    try:
        before=model_hashes(backend.model);tap=QueryTap(backend)
        head,layer,layer_path=classifier(backend)
        full_classifier_weight=layer.weight.detach().cpu().numpy().copy()
        full_classifier_bias=layer.bias.detach().cpu().numpy().copy()
        report.update(model_loading=backend.coverage,parameter_path=layer_path,
                      original_state_sha256=hashlib.sha256(json.dumps(before,sort_keys=True).encode()).hexdigest())
        rows=dataset['frames']if action=='fit'else[f for f in dataset['frames']if f['role']=='training'][:1]
        caches=[]
        for row in rows:
            idle();source=row['source'];reader=Inputs(replace(cfg,recording_root=str(ROOT/source['recording'])),time.monotonic)
            frame=reader.recorded(source['metadata']);geometry.validate_inputs(frame.request,frame.metadata)
            points=geometry.prepare(np.column_stack((frame.xyz,frame.intensity)))
            tap.reset();prediction=backend.predict(points);cache=tap.finish(prediction)
            assignment=assign_supervision(cache['boxes'],row)
            cache['targets']=np.asarray(assignment['targets'],np.float32)
            cache['targets'][cache['query_labels']!=8]=-1
            cache['frame_id']=row['frame_id'];cache['role']=row['role']
            np.savez(out/(row['frame_id']+'-features.npz'),**{k:v for k,v in cache.items()if isinstance(v,np.ndarray)})
            caches.append(cache)
            write(out/(row['frame_id']+'-baseline.json'),prediction)
            report['records'].append(dict(frame_id=row['frame_id'],role=row['role'],
                input_points=len(frame.xyz),native_predictions=len(prediction['native_prediction']['boxes']),
                positive_queries=int((cache['targets']==1).sum()),negative_queries=int((cache['targets']==0).sum()),
                ignored_queries=int((cache['targets']<0).sum()),source_metadata_sha256=source['metadata_sha256']))
        training=[c for c in caches if c['role']=='training']
        trained=train_row(training,steps=settings['diagnostic_steps']if action=='diagnostic'else settings['fit_steps'],
            learning_rate=settings['learning_rate'],distillation_weight=settings['distillation_weight'],l2_weight=settings['l2_weight'],supervision=supervision)
        write(out/'loss-trace.json',trained['trace'])
        np.savez(out/'candidate-pedestrian-row.npz',weight=trained['weight'],bias=trained['bias'])
        report['training_performed']=True
        report['training_kind']='single_frame_gradient_diagnostic_not_deployable'if action=='diagnostic'else'reviewed_native_classifier_row_fit'
        report['gradient_finite_and_nonzero']=all(np.isfinite(r['gradient_norm'])for r in trained['trace'])and any(r['gradient_norm']>0 for r in trained['trace'])
        report['loss_decreased']=trained['trace'][-1]['loss']<trained['trace'][0]['loss']
        report['cache_evaluation']=[dict(frame_id=c['frame_id'],role=c['role'],
            before=proposal_metrics(c),after=proposal_metrics(c,trained['weight'],trained['bias']))for c in caches]
        if supervision=='person-positive':
            report['person_evaluation']=[dict(frame_id=c['frame_id'],role=c['role'],
                before=person_metrics(c,row),after=person_metrics(c,row,trained['weight'],trained['bias']))
                for row,c in zip(rows,caches)]
            report['limitations']=['positive-only cannot establish background precision or chair false-positive improvement',
                'row-only cannot create a missing pedestrian query or repair geometry',
                'unapproved queries use frozen-teacher regularization, never negative GT',
                'seen historical positive objects are not independent accuracy validation']
        idle();apply_row(backend,trained['weight'],trained['bias'])
        changed=[name for name,digest in model_hashes(backend.model).items()if digest!=before[name]]
        allowed={layer_path+'.weight',layer_path+'.bias'}
        if not changed or not set(changed)<=allowed:raise ValueError('parameters outside final classifier changed')
        after_weight=layer.weight.detach().cpu().numpy();after_bias=layer.bias.detach().cpu().numpy()
        indices=[i for i in range(10)if i!=8]
        if not np.array_equal(after_weight[indices],full_classifier_weight[indices])or not np.array_equal(after_bias[indices],full_classifier_bias[indices]):
            raise ValueError('other class classifier rows changed')
        report.update(changed_parameters=changed,only_pedestrian_row_changed=True,other_class_rows_unchanged=True,
            geometry_parameters_unchanged=True,query_initializer_unchanged=True)
        # Actual complete network executions after applying the candidate, including every held-out-role frame.
        report['actual_candidate_checks']=[]
        for row,baseline_cache in zip(rows,caches):
            idle();tap.reset();source=row['source']
            frame=Inputs(replace(cfg,recording_root=str(ROOT/source['recording'])),time.monotonic).recorded(source['metadata'])
            result=backend.predict(geometry.prepare(np.column_stack((frame.xyz,frame.intensity))));candidate_cache=tap.finish(result)
            if (not np.array_equal(candidate_cache['query_labels'],baseline_cache['query_labels'])
                or not np.allclose(candidate_cache['full_boxes'],baseline_cache['full_boxes'],atol=.002,rtol=.0002)):
                raise ValueError('candidate changed frozen query geometry')
            expected=baseline_cache['features']@trained['weight']+trained['bias'][0]
            if not np.allclose(candidate_cache['base_logits'],expected,atol=.002,rtol=.0002):
                raise ValueError('actual candidate logits differ from trained row')
            write(out/(row['frame_id']+'-candidate.json'),result)
            report['actual_candidate_checks'].append(dict(frame_id=row['frame_id'],role=row['role'],
                native_geometry_unchanged=True,trained_logits_reproduced=True))
        if fingerprint(prepare_dataset(session))!=identity:raise ValueError('reviewed dataset changed while training')
        report.update(completed=True,state='diagnostic_complete'if action=='diagnostic'else'offline_candidate_needs_independent_evaluation',
            actual_model_candidate_forward_verified=True,original_files_unchanged=True)
        metadata=dict(schema='agps-bevfusion-pedestrian-row-candidate-v1',base_checkpoint_sha256=backend.coverage['checkpoint_sha256'],
            mode='L',parameter_path=layer_path,native_class=8,dataset_identity=identity,
            geometry_profile_sha256=geometry.digest,candidate_sha256=sha(out/'candidate-pedestrian-row.npz'),
            candidate_kind=report['training_kind'],supervision_policy=supervision,deployment_allowed=False,other_classes_and_geometry_unchanged=True)
        write(out/'candidate.json',metadata)
        print(json.dumps({k:report.get(k)for k in ('state','completed','training_kind','loss_decreased','only_pedestrian_row_changed','deployment_allowed')},ensure_ascii=False))
        return 0
    except Exception as e:
        report.update(state='failed',error=type(e).__name__+':'+str(e));raise
    finally:
        if tap:tap.close()
        backend.close();write(out/'summary.json',report)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('action',choices=['plan','diagnostic','fit'])
    p.add_argument('--session',type=Path,default=ROOT/'data/annotation3d/sessions/lab_cam1_at128_20261110_01')
    p.add_argument('--supervision',choices=['hard-negative','person-positive'],default='hard-negative')
    p.add_argument('--run',help='New isolated run name; default uses an increasing action-specific number')
    a=p.parse_args()
    if a.action=='plan':return execute(a.action,a.session,a.run,a.supervision)
    runs=ROOT/'data/bevfusion/runtime/adaptation-runs';runs.mkdir(parents=True,exist_ok=True)
    with (runs/'.worker.lock').open('a+b')as lock:
        try:fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        except BlockingIOError:
            print('Another offline adaptation job is running; no model or controls changed.');return 3
        if a.run is None:
            index=1
            prefix='person_positive'if a.supervision=='person-positive'else'hard_negative'
            while (runs/f'{prefix}_{a.action}_{index:03d}').exists():index+=1
            a.run=f'{prefix}_{a.action}_{index:03d}'
        return execute(a.action,a.session,a.run,a.supervision)


if __name__=='__main__':raise SystemExit(main())
