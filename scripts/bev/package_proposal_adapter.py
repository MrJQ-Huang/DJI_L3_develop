#!/usr/bin/env python3
"""Package a reviewed weak-2D experiment; never select it in live config."""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def package(assessment, review_path, output):
    from calibration_system.bev.config import BevConfig
    from calibration_system.bev.model_adapter import projection_binding_from_config

    report = json.loads((assessment/'summary.json').read_text())
    review = json.loads(review_path.read_text())
    if (report.get('schema') != 'bev-weak-proposal-assessment-v1'
            or not all(report.get(k) is True for k in ('completed', 'machine_gates_passed',
                'source_preservation_verified', 'frozen_model_state_exact'))
            or report.get('accepted') is not False
            or review.get('assessment_sha256') != sha(assessment/'summary.json')
            or review.get('source_fixture_review_passed') is not True
            or review.get('walking_projection_review_passed') is not True
            or review.get('ground_truth_3d') is not False):
        raise ValueError('completed fixed-weight assessment and explicit limited-scope review required')
    root = ROOT/'data/bev/artifacts/adapters'
    if not output.resolve().is_relative_to(root.resolve()) or output.resolve() == root.resolve():
        raise ValueError('adapter destination must be a new directory under artifacts/adapters')
    cfg = BevConfig.from_file(ROOT/'deploy/bev_lcl/configs/front_lcl.json')
    if cfg.model_adapter_manifest:
        raise ValueError('package before selecting any live adapter')
    output.mkdir(parents=True, exist_ok=False)

    def write(name, value):
        (output/name).write_text(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False))
        return dict(path=name, sha256=sha(output/name))

    def copy(name, path):
        shutil.copyfile(path, output/name)
        return dict(path=name, sha256=sha(output/name))

    weights = copy('pedestrian-weights.npz', assessment/'candidate-pedestrian-weights.npz')
    if weights['sha256'] != report['candidate_weights_sha256']:
        raise ValueError('candidate weights changed')
    raw_assessment = copy('proposal-assessment.json', assessment/'summary.json')
    source_review = copy('source-review.json', review_path)
    stage2 = ROOT/'data/bev/runtime/walking-comparison/weak-head-refine-20261110'
    raw_training = copy('original-rejected-dense-refinement.json', stage2/'summary.json')
    training = dict(schema='bev-reviewed-proposal-adaptation-v1', completed=True, accepted=True,
        acceptance_scope='experimental existing-proposal classification on historical 2D review only',
        training_performed=True, source_preservation_verified=True, frozen_model_state_exact=True,
        source_checkpoint_sha256=report['source_checkpoint_sha256'],
        source_pedestrian_weights_sha256=report['source_pedestrian_weights_sha256'],
        candidate=dict(npz_sha256=weights['sha256']), application='source_pedestrian_proposals',
        raw_training=raw_training, raw_assessment=raw_assessment, independent_review=source_review,
        earlier_dense_candidates_remain_rejected=True, ground_truth_3d=False,
        validation_order_limitation=review['validation_order_limitation'])
    training_ref = write('reviewed-training.json', training)
    evidence = dict(schema='agps-bev-adaptation-evaluation', completed=True, accepted=True,
        source_preservation_verified=True, scope='historical_2d_only', ground_truth_3d=False,
        display_threshold=.30, candidate_weights_sha256=weights['sha256'],
        regression_and_direction_parameters_unchanged=True, nonpedestrian_parameters_unchanged=True,
        all_biases_unchanged=True, source_fixture_review_passed=True, training_report=training_ref,
        inventory=[], fixtures=[], deployment_verification_required=True)
    for phase, role in [('selection', 'selection'), ('historical-check', 'check')]:
        rows = [r for r in report['records'] if r['phase']==phase]
        positive = [r for r in rows if r['kind']=='operator_roi']
        negative = [r for r in rows if r['kind']=='image_negative']
        evidence[role] = dict(operator_frames=len(positive), negative_frames=len(negative),
            baseline_visible_matches=sum(r['baseline']['visible_operator_match'] for r in positive),
            candidate_visible_matches=sum(r['candidate']['visible_operator_match'] for r in positive),
            baseline_negative_candidates=sum(r['baseline']['visible_candidates'] for r in negative),
            candidate_negative_candidates=sum(r['candidate']['visible_candidates'] for r in negative))
        for r in rows:
            key=('walking' if r['kind']=='operator_roi' else 'empty')+f'-{r["sequence"]:08d}'
            cache_dir=ROOT/'data/bev/runtime/walking-comparison/weak-head-20261110' if role=='selection' else assessment
            source=json.loads((cache_dir/f'cache-{key}.json').read_text())['source']
            item=dict(schema='agps-bev-adapter-frame-review', role=role, kind=r['kind'],
                candidate_weights_sha256=weights['sha256'], score_threshold=.30,
                source=dict(image_sha256=source['image']['sha256'], cloud_sha256=source['cloud']['sha256']),
                baseline=r['baseline'], candidate=r['candidate'])
            evidence['inventory'].append(dict(role=role,result=write(f'{role}-{key}.json', item)))
    for check in report['fixture_checks']:
        name=check['fixture']
        evidence['fixtures'].append(dict(frame=name,result=write(f'fixture-{name}.json',dict(
            schema='agps-bev-adapter-fixture-review',frame=name,candidate_weights_sha256=weights['sha256'],
            passed=check['passed'], exact_proposal_preservation=check, independent_review=source_review))))
    binding = projection_binding_from_config(cfg)
    profile=json.loads(Path(cfg.geometry_profile).read_text())
    manifest=dict(schema='agps-bev-pedestrian-head-adapter', version=1, mode='CL',
        classes=['Pedestrian','Cyclist','Car'], qa_status='experimental', method='weak_2d_roi_head_training',
        application='source_pedestrian_proposals',parameter='v19_head.conv_cls.weight',output_rows='0::3',
        source_checkpoint_sha256=report['source_checkpoint_sha256'],
        source_pedestrian_weights_sha256=report['source_pedestrian_weights_sha256'],
        profile=dict(sha256=sha(Path(cfg.geometry_profile)), projection_sha256=binding['sha256'],
            camera_serial=profile['camera']['serial'],lidar_id=profile['lidar']['lidar_id'],
            lidar_serial=profile['lidar']['serial']), weights=weights,
        evaluation=write('evaluation.json',evidence))
    write('manifest.json',manifest)
    return output/'manifest.json'


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--assessment',type=Path,required=True)
    p.add_argument('--review',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True)
    args=p.parse_args()
    print(package(args.assessment,args.review,args.output))
