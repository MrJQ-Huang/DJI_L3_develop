#!/usr/bin/env python3
"""Assess SAME Stage 2 NPZ as weak 2D learned proposal rescoring; no refit.

Use production PedestrianProposalAdapter.rescore on frozen Stage 1 features
and ORIGINAL post-NMS predictions. Every box, heading, label, pool, order and
non-Pedestrian score must remain exact. No new objects, score multiplier,
threshold changes or 3D supervision. Native historical source forwards are
allowed only after selection/source gates pass, once, under a disabled ack.
Main must independently review source fixtures before any acceptance/deployment.
"""
import argparse
import copy
from dataclasses import replace
import json
from pathlib import Path
import shutil
import sys
import time

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
from scripts.bev import probe_weak_head as old
from scripts.bev import refine_weak_head as refine

APPLICATION = 'original_post_nms_pedestrian_rescore'


def exact_proposal_invariants(baseline, candidate):
    """Freeze original post-NMS structure and every non-Pedestrian score."""
    import math
    unchanged = {k: v for k, v in baseline.items() if k != 'scores'}
    after = {k: v for k, v in candidate.items() if k != 'scores'}
    if unchanged != after or len(candidate['scores']) != len(baseline['scores']):
        raise ValueError('original proposal pool/order/boxes/headings/labels/metadata changed')
    for label, source, score in zip(baseline['labels'], baseline['scores'], candidate['scores']):
        if not math.isfinite(score) or not 0 <= score <= 1:
            raise ValueError('invalid rescored probability')
        if label != 0 and score != source:
            raise ValueError('non-Pedestrian score changed')
    return dict(original_proposals_exact=True, geometry_and_heading_exact=True,
                labels_and_order_exact=True, nonpedestrian_scores_exact=True)


def rescore_cached(adapter, value):
    baseline = copy.deepcopy(value['baseline'])
    supplied = copy.deepcopy(baseline)
    prediction = adapter.rescore(value, supplied)
    if supplied != baseline:
        raise ValueError('runner mutated the original prediction')
    invariants = exact_proposal_invariants(baseline, prediction)
    associations = copy.deepcopy(adapter.last_associations)
    expected = {i for i, label in enumerate(baseline['labels']) if label == 0}
    found = [row['box_index'] for row in associations]
    if len(found) != len(expected) or set(found) != expected:
        raise ValueError('every original Pedestrian must have one source-anchor mapping')
    count = value['full_cls_scores'].numel() // 3
    for row in associations:
        i = row['box_index']
        if (row['source_score'] != baseline['scores'][i] or row['adapted_score'] != prediction['scores'][i]
                or row.get('geometry_and_heading_preserved') is not True
                or not 0 <= row['flat_anchor_index'] < count):
            raise ValueError('runner source-anchor/score/heading identity evidence mismatch')
    return prediction, associations, invariants


def assessment_passes(records, phase):
    return (all(r['original_proposals_exact'] for r in records)
            and refine.comparison_passes(records, phase))


def bind_stage2(directory, path_mappings, previous):
    from calibration_system.bev.config import remap_path
    from scripts.bev.compare_field_modes import sha_file
    directory = Path(directory).resolve(strict=True)
    path = directory / 'summary.json'
    report = json.loads(path.read_text())
    if (report.get('schema') != 'bev-weak-head-refinement-v1' or report.get('completed') is not True
            or report.get('training_performed') is not True or report.get('accepted') is not False
            or report.get('deployed') is not False or report.get('frozen_model_state_exact') is not True
            or report.get('source_preservation_verified') is not True or report.get('selected_once') is not None
            or any(r.get('phase') == 'historical-check' for r in report.get('records', []))
            or list(directory.glob('*historical-check*'))):
        raise ValueError('require rejected, preserved Stage 2 with historical check untouched')
    for key in ('source_checkpoint_sha256', 'source_model_state_sha256', 'source_pedestrian_weights_sha256'):
        if report.get(key) != previous[key]:
            raise ValueError('Stage 1/Stage 2 source identity mismatch: ' + key)
    expected_hp = {k: v for k, v in refine.asdict(refine.HP).items() if k not in ('max_fixture_logit_mse', 'max_fixture_logit_abs')}
    if report.get('hyperparameters') != expected_hp or report['candidate']['file'] != 'candidate-pedestrian-weights.npz':
        raise ValueError('require the original fixed 480-step/25% Stage 2 NPZ')
    hashes = {str(path): sha_file(path)}
    for source, digest in report['source_hashes'].items():
        local = Path(remap_path(source, path_mappings)).resolve(strict=True)
        refine.verify_digest(local, digest)
        hashes[str(local)] = digest
    if str(Path(refine.__file__).resolve()) not in hashes:
        raise ValueError('Stage 2 must bind the unchanged refiner script')
    weights = directory / report['candidate']['file']
    refine.verify_digest(weights, report['candidate']['npz_sha256'])
    for source in (weights, directory / 'plan.json', directory / 'candidate-evaluation.json'):
        hashes[str(source)] = sha_file(source)
    return report, weights, hashes


def run(args):
    from scripts.bev.worker import configure_cpu_environment, cpu_budget_backend_factory
    budget = configure_cpu_environment()
    import numpy as np
    from calibration_system.bev.config import BevConfig, remap_path
    from calibration_system.bev.backend import CHECKPOINT_SHA256, prepare_frame
    from calibration_system.bev.adapters import Inputs
    from calibration_system.bev.geometry import Geometry
    from scripts.bev.compare_field_modes import selected_sources, require_idle, save, sha_file
    from calibration_system.bev.proposal_adapter import PedestrianProposalAdapter

    args = argparse.Namespace(**vars(args))
    for key in ('config', 'recording', 'split', 'rois', 'negatives', 'stage1', 'stage2', 'output'):
        setattr(args, key, Path(remap_path(str(getattr(args, key)), args.path_mappings)).resolve())
    cfg = BevConfig.from_file(args.config, path_mappings=args.path_mappings)
    if getattr(cfg, 'model_adapter_manifest', None) or getattr(cfg, 'proposal_adapter_manifest', None):
        raise ValueError('assessment requires the original source backend without an active adapter')
    cfg = replace(cfg, recording_root=str(args.recording.resolve(strict=True)), image_engine_manifest=None, image_engine_required=False)
    allowed = Path(cfg.runtime_dir).resolve() / 'walking-comparison'
    out = args.output
    if (out == allowed or not out.is_relative_to(allowed) or out.is_relative_to(args.stage1)
            or out.is_relative_to(args.stage2) or cfg.recording_root != str((ROOT / old.WALKING).resolve(strict=True))):
        raise ValueError('require original walking data and a NEW walking-comparison output outside earlier artifacts')
    previous, hashes, metadata = refine.stage1_inputs(args.stage1, args.path_mappings)
    stage2, weights_path, more = bind_stage2(args.stage2, args.path_mappings, previous)
    hashes.update(more)
    if previous['source_checkpoint_sha256'] != CHECKPOINT_SHA256:
        raise ValueError('unexpected original checkpoint')
    rois = old.validate_labels(json.loads(args.rois.read_text()), json.loads(args.negatives.read_text()))
    walking, more = selected_sources(cfg, list(old.ADJUSTMENT + old.HOLDOUT), args.split)
    hashes.update(more)
    neg_cfg = replace(cfg, recording_root=str((ROOT / old.EMPTY).resolve(strict=True)))
    negatives, more = selected_sources(neg_cfg, list(old.NEG_SELECTION + old.NEG_CHECK))
    hashes.update(more)
    for row in walking:
        if row['partition'] != rois[row['sequence']]['partition'] or row['image']['sha256'] != rois[row['sequence']]['image_sha256']:
            raise ValueError('operator ROI split/image identity mismatch')
    for negative, rows in ((False, walking), (True, negatives)):
        for row in rows:
            name = ('empty' if negative else 'walking') + f'-{row["sequence"]:08d}'
            if name in metadata and row != metadata[name]['source']:
                raise ValueError('cached frame identity differs from original paired input')
    geometry = Geometry(cfg)
    if geometry.provenance() != previous['geometry']:
        raise ValueError('source geometry differs from cached feature geometry')
    runner_path = ROOT / 'calibration_system/bev/proposal_adapter.py'
    for path in (args.config, args.rois, args.split, args.negatives, Path(__file__), runner_path, geometry.path, geometry.evidence_path):
        hashes[str(Path(path).resolve())] = sha_file(path)
    report = dict(schema='bev-weak-proposal-assessment-v1', stage='experimental', application=APPLICATION,
                  method='weak_2d_learned_proposal_rescoring', completed=False, training_performed=False,
                  accepted=False, machine_gates_passed=False, deployed=False, ground_truth_3d=False,
                  source_fixture_review_passed=False, review_required=True,
                  scope='historical_2d_only', evaluation_scope='already historically seen and correlated; not full 3D fine-tuning or 3D AP',
                  stage1_directory=str(args.stage1), stage2_directory=str(args.stage2), earlier_candidates_remain_rejected=True,
                  candidate_weights_sha256=stage2['candidate']['npz_sha256'], source_hashes=hashes,
                  source_checkpoint_sha256=CHECKPOINT_SHA256, source_model_state_sha256=previous['source_model_state_sha256'],
                  source_pedestrian_weights_sha256=previous['source_pedestrian_weights_sha256'],
                  inherited_training_hyperparameters=stage2['hyperparameters'],
                  assessment_protocol=dict(display_threshold=.3, min_selection_matches=4, min_historical_matches=3,
                      original_post_nms_pool_order_boxes_heading_labels_exact=True, nonpedestrian_scores_exact=True,
                      original_visible_source_pedestrians_retained=True, no_new_objects=True,
                      fixed_original_npz_no_refit=True, per_negative_frame_candidate_count_cannot_increase=True,
                      historical_check='one candidate once only after source and selection pass; no refit/retry'),
                  source_gate_policy='original source Pedestrians >=.3 must remain >=.3; promotions only among exact existing original Pedestrians >=.1; Main reviews five source fixtures and promoted Pedestrians',
                  application_scope='cannot recover objects absent from original post-NMS Pedestrian proposals, including frame 228',
                  model_weights_modified=False, all_biases_unchanged=True,
                  regression_and_direction_parameters_unchanged=True, nonpedestrian_parameters_unchanged=True,
                  records=[], fixture_checks=[])
    out.mkdir(parents=True, exist_ok=False)
    save(out / 'plan.json', report)
    if args.plan_only:
        return report
    backend, adapter, initial_state = None, None, None
    try:
        if not cfg.device.startswith('cuda:'):
            raise ValueError('actual source/native runtime requires coordinated managed CUDA; use plan-only on CPU')
        report['idle_ack'] = require_idle(cfg)
        backend = cpu_budget_backend_factory(budget)(cfg, 'CL')
        torch, model = backend.torch, backend.model
        model.requires_grad_(False).eval()
        initial_state = old.state_sha(model)
        if initial_state != previous['source_model_state_sha256']:
            raise ValueError('loaded original model state differs from source caches')
        head = model.v19_head
        if model.mode != 'CL' or model.head is not head or dict(head.test_cfg) != previous['native_test_cfg']:
            raise ValueError('source head/postprocessing contract changed')
        source_rows = head.conv_cls.weight[0::3].detach().cpu().contiguous().numpy()
        if old.row_bytes_sha(source_rows) != previous['source_pedestrian_weights_sha256']:
            raise ValueError('source Pedestrian weights changed')
        with np.load(weights_path, allow_pickle=False) as arrays:
            if arrays.files != ['pedestrian_weights']:
                raise ValueError('Stage 2 NPZ must contain only pedestrian_weights')
            weights = arrays['pedestrian_weights'].copy()
        if weights.dtype != np.float32 or weights.shape != source_rows.shape or not np.isfinite(weights).all():
            raise ValueError('invalid frozen Stage 2 weight array')
        adapter = PedestrianProposalAdapter(head, weights, torch)
        # Copy the identical bytes for a self-contained review artifact, no re-save.
        with weights_path.open('rb') as source, (out / weights_path.name).open('xb') as destination:
            shutil.copyfileobj(source, destination)
        refine.verify_digest(out / weights_path.name, stage2['candidate']['npz_sha256'])
        report['candidate'] = dict(stage2['candidate'], application=APPLICATION, accepted=False,
                                   source_file=str(weights_path), unchanged_npz_bytes=True)
        cache = refine.BoundCache(backend, cfg, out, lambda: require_idle(cfg), args.stage1, metadata)

        def rescore(value):
            require_idle(cfg)
            return rescore_cached(adapter, value)

        promotions = []
        for name in old.FIXTURES:
            value = cache.load('fixture-' + name)
            candidate, associations, invariants = rescore(value)
            gate = refine.source_functional_gate(value['baseline'], candidate)
            check = dict(fixture=name, **gate, **invariants)
            report['fixture_checks'].append(check)
            promotions.extend(dict(fixture=name, **p) for p in gate['newly_promoted_pedestrians'])
            save(out / f'fixture-check-{name}.json', dict(check, baseline=value['baseline'], candidate=candidate,
                                                        exact_source_anchor_associations=associations))
        save(out / 'source-fixture-review-required.json', dict(source_fixture_review_passed=False, review_required=True,
             candidate_weights_sha256=report['candidate_weights_sha256'], application=APPLICATION,
             fixture_frame_files=[str(Path(cfg.bundle_dir) / 'fixtures' / name / 'frame.json') for name in old.FIXTURES],
             promotions=promotions))

        def evaluate(rows, phase):
            records = []
            for row, negative in rows:
                name = ('empty' if negative else 'walking') + f'-{row["sequence"]:08d}'
                value = cache.load(name)
                prediction, associations, invariants = rescore(value)
                roi = None if negative else rois[row['sequence']]
                result = dict(sequence=row['sequence'], kind='image_negative' if negative else 'operator_roi', phase=phase,
                              baseline=old.metrics(value['baseline'], geometry, roi), candidate=old.metrics(prediction, geometry, roi),
                              visible_nonpedestrian_preserved=True, **invariants)
                records.append(result)
                save(out / f'{phase}-{name}.json', dict(result, baseline_prediction=value['baseline'], candidate_prediction=prediction,
                                                       exact_source_anchor_associations=associations))
            report['records'].extend(records)
            return records

        selection_rows = [(r, False) for r in walking if r['sequence'] in old.ADJUSTMENT]
        selection_rows += [(r, True) for r in negatives if r['sequence'] in old.NEG_SELECTION]
        report['selection_passed'] = assessment_passes(evaluate(selection_rows, 'selection'), 'selection')
        report['source_functional_gates_passed'] = all(c['passed'] for c in report['fixture_checks'])
        if not report['selection_passed'] or not report['source_functional_gates_passed']:
            report['rejection'] = 'Same fixed NPZ proposal rescoring fails source or selection gates; historical check untouched.'
        else:
            report['selected_once'] = report['candidate_weights_sha256']
            save(out / 'historical-check-started.json', dict(selected_once=report['selected_once'], application=APPLICATION,
                                                           no_refit=True, no_retry=True, historical_2d_only=True))
            check_rows = [(r, False) for r in walking if r['sequence'] in old.HOLDOUT]
            check_rows += [(r, True) for r in negatives if r['sequence'] in old.NEG_CHECK]
            for row, negative in check_rows:
                config = neg_cfg if negative else cfg
                frame = Inputs(config, time.monotonic).recorded(row['relative'])
                if frame.request != row['request'] or frame.cloud_identity['sha256'] != row['cloud']['sha256']:
                    raise ValueError('historical paired input identity changed')
                if not negative and rois[row['sequence']]['original_size'] != [frame.image_bgr.shape[1], frame.image_bgr.shape[0]]:
                    raise ValueError('historical ROI/image dimensions differ')
                prepared = prepare_frame(frame, geometry, 'CL')
                name = ('empty' if negative else 'walking') + f'-{row["sequence"]:08d}'
                cache.capture(name, lambda: backend.predict(prepared, frame, geometry), row)
            report['historical_check_passed'] = assessment_passes(evaluate(check_rows, 'historical-check'), 'historical-check')
            report['machine_gates_passed'] = report['historical_check_passed']
            if report['machine_gates_passed']:
                report['pending_review'] = 'Machine gates passed; Main must independently review source fixtures/promotions before acceptance.'
            else:
                report['rejection'] = 'Single historical proposal-rescoring check failed; no refit or retry.'
        report['completed'] = True
    except Exception as exc:
        report.update(completed=False, machine_gates_passed=False, error=f'{type(exc).__name__}: {exc}')
        raise
    finally:
        try:
            if backend is not None and initial_state is not None:
                report['frozen_model_state_exact'] = old.state_sha(backend.model) == initial_state
                if (not report['frozen_model_state_exact'] or
                        any(p.requires_grad or p.grad is not None for p in backend.model.parameters())):
                    raise ValueError('original model state/gradient invariant violated')
            changed = [p for p, digest in hashes.items() if sha_file(p) != digest]
            report['source_preservation_verified'] = not changed
            if changed:
                raise ValueError('frozen source/earlier artifacts/runner changed: ' + repr(changed))
        except Exception as exc:
            report.update(completed=False, machine_gates_passed=False, preservation_error=f'{type(exc).__name__}: {exc}')
            raise
        finally:
            if adapter is not None:
                adapter.close()
            if backend is not None:
                backend.close()
            if report.get('candidate'):
                save(out / 'candidate-evaluation.json', dict(report['candidate'], machine_gates_passed=report['machine_gates_passed'],
                     source_fixture_review_passed=False, scope=report['scope'], method=report['method']))
            save(out / 'summary.json', report)
    return report


def main(argv=None):
    p = old.parser()
    p.description = __doc__
    p.add_argument('--stage1', type=Path, default=ROOT / 'data/bev/runtime/walking-comparison/weak-head-20261110')
    p.add_argument('--stage2', type=Path, default=ROOT / 'data/bev/runtime/walking-comparison/weak-head-refine-20261110')
    args = p.parse_args(argv)
    args.path_mappings = {}
    for mapping in args.path_map:
        if '=' not in mapping:
            p.error('--path-map requires absolute HOST=CONTAINER')
        source, target = mapping.split('=', 1)
        if not Path(source).is_absolute() or not Path(target).is_absolute():
            p.error('--path-map requires absolute HOST=CONTAINER')
        args.path_mappings[source] = target
    result = run(args)
    print(json.dumps({k: result.get(k) for k in ('completed', 'training_performed', 'machine_gates_passed', 'accepted', 'rejection', 'pending_review')}, allow_nan=False))
    return 0 if args.plan_only or result['machine_gates_passed'] else 2


if __name__ == '__main__':
    sys.exit(main())
