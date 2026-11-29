#!/usr/bin/env python3
"""Stage 2 development experiment using hash-bound Stage 1 frozen CL caches.

One fixed CPU classifier refit, from ORIGINAL source rows: 480 Adam steps,
25% source-relative row norm cap. Original Stage 1 remains rejected/immutable.
Native decode/NMS and any historical check forwards require managed CUDA and
fresh disabled acknowledgements. This script never controls or deploys models.
Functional source checks precede one historical check; Main must separately
review all five source fixtures and newly promoted Pedestrians before acceptance.
"""
import argparse
from dataclasses import asdict, dataclass, replace
import json
import math
from pathlib import Path
import sys
import time

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
from scripts.bev import probe_weak_head as old

HP = replace(old.HP, steps=480, max_row_delta_fraction=.25)


@dataclass(frozen=True)
class SourceProtocol:
    visible_score: float = .3
    old_pedestrian_support_score: float = .1
    geometry_abs_tolerance_m: float = .002
    yaw_abs_tolerance_rad: float = .002
    nonpedestrian_score_abs_tolerance: float = .002
    protocol_id: str = 'weak-head-stage2-480-25pct-functional-v1'


PROTOCOL = SourceProtocol()  # Frozen before caches are fitted or checked.


def box_equal(a, b, protocol=PROTOCOL):
    """Tight model-coordinate geometry, including direction; never 2D IoU."""
    if len(a) != 7 or len(b) != 7 or not all(math.isfinite(v) for v in (*a, *b)):
        return False
    yaw_error = abs(math.atan2(math.sin(a[6] - b[6]), math.cos(a[6] - b[6])))
    return (all(abs(a[i] - b[i]) <= protocol.geometry_abs_tolerance_m for i in range(6))
            and yaw_error <= protocol.yaw_abs_tolerance_rad)


def match_boxes(baseline, candidate, old_indices, new_indices, score_tolerance=None, protocol=PROTOCOL):
    """Maximum one-to-one matching; duplicated boxes cannot hide lost objects."""
    edges = {}
    for i in old_indices:
        edges[i] = [j for j in new_indices if baseline['labels'][i] == candidate['labels'][j]
                    and box_equal(baseline['boxes'][i], candidate['boxes'][j], protocol)
                    and (score_tolerance is None or abs(baseline['scores'][i] - candidate['scores'][j]) <= score_tolerance)]
    owner = {}

    def augment(i, seen):
        for j in edges[i]:
            if j in seen:
                continue
            seen.add(j)
            if j not in owner or augment(owner[j], seen):
                owner[j] = i
                return True
        return False

    for i in old_indices:
        augment(i, set())
    pairs = sorted((i, j) for j, i in owner.items())
    return pairs, sorted(set(old_indices) - {i for i, _ in pairs}), sorted(set(new_indices) - set(owner))


def source_functional_gate(baseline, candidate, include_pedestrians=True, protocol=PROTOCOL):
    def indices(pred, labels, threshold):
        return [i for i, (label, score) in enumerate(zip(pred['labels'], pred['scores']))
                if label in labels and score >= threshold]

    old_other = indices(baseline, (1, 2), protocol.visible_score)
    new_other = indices(candidate, (1, 2), protocol.visible_score)
    other_pairs, lost_other, added_other = match_boxes(baseline, candidate, old_other, new_other,
                                                     protocol.nonpedestrian_score_abs_tolerance, protocol)
    result = dict(visible_nonpedestrian_preserved=not lost_other and not added_other,
                  nonpedestrian_matches=[dict(baseline_index=i, candidate_index=j) for i, j in other_pairs],
                  lost_or_changed_visible_nonpedestrian_indices=lost_other,
                  additional_or_changed_visible_nonpedestrian_indices=added_other)
    if not include_pedestrians:
        return dict(result, passed=result['visible_nonpedestrian_preserved'])
    old_visible = indices(baseline, (0,), protocol.visible_score)
    new_visible = indices(candidate, (0,), protocol.visible_score)
    retained, lost, unmatched = match_boxes(baseline, candidate, old_visible, new_visible, protocol=protocol)
    used_old = {i for i, _ in retained}
    support = [i for i in indices(baseline, (0,), protocol.old_pedestrian_support_score) if i not in used_old]
    promoted, _, disjoint = match_boxes(baseline, candidate, support, unmatched, protocol=protocol)
    promotions = [dict(baseline_index=i, candidate_index=j, baseline_score=baseline['scores'][i],
                       candidate_score=candidate['scores'][j], baseline_box=baseline['boxes'][i],
                       candidate_box=candidate['boxes'][j], requires_image_review=True) for i, j in promoted]
    result.update(old_visible_pedestrian_count=len(old_visible), candidate_visible_pedestrian_count=len(new_visible),
                  retained_visible_pedestrian_matches=[dict(baseline_index=i, candidate_index=j) for i, j in retained],
                  lost_visible_pedestrian_indices=lost, disjoint_new_visible_pedestrian_indices=disjoint,
                  newly_promoted_pedestrians=promotions)
    result['passed'] = result['visible_nonpedestrian_preserved'] and not lost and not disjoint
    return result


def comparison_passes(records, phase):
    positives = [r for r in records if r['kind'] == 'operator_roi']
    negatives = [r for r in records if r['kind'] == 'image_negative']
    if phase == 'selection':
        expected_positive, expected_negative, minimum = old.ADJUSTMENT, old.NEG_SELECTION, HP.min_selection_matches
    elif phase == 'historical-check':
        expected_positive, expected_negative, minimum = old.HOLDOUT, old.NEG_CHECK, HP.min_historical_matches
    else:
        raise ValueError('unknown evaluation phase')
    if (len(positives) != len(expected_positive) or len(negatives) != 6
            or {r['sequence'] for r in positives} != set(expected_positive)
            or {r['sequence'] for r in negatives} != set(expected_negative)):
        return False
    candidate_hits = sum(r['candidate']['visible_operator_match'] for r in positives)
    baseline_hits = sum(r['baseline']['visible_operator_match'] for r in positives)
    return (candidate_hits >= minimum and candidate_hits > baseline_hits
            and all(r['visible_nonpedestrian_preserved'] for r in records)
            and all(r['candidate'][key] <= r['baseline'][key] for r in negatives
                    for key in ('visible_candidates', 'visible_pedestrians')))


def verify_digest(path, expected):
    from scripts.bev.compare_field_modes import sha_file
    if not isinstance(expected, str) or len(expected) != 64 or sha_file(path) != expected:
        raise ValueError('hash-bound source changed: ' + str(path))


def stage1_inputs(directory, path_mappings):
    """Bind every reused artifact before fitting; refuse opened historical data."""
    from calibration_system.bev.config import remap_path
    from scripts.bev.compare_field_modes import sha_file
    directory = Path(directory).resolve(strict=True)
    summary_path = directory / 'summary.json'
    summary = json.loads(summary_path.read_text())
    if (summary.get('schema') != 'bev-weak-head-probe-v1' or summary.get('completed') is not True
            or summary.get('training_performed') is not True or summary.get('accepted') is not False
            or summary.get('deployed') is not False or summary.get('frozen_model_state_exact') is not True
            or summary.get('source_preservation_verified') is not True or summary.get('selected_once') is not None
            or any(r.get('phase') == 'historical-check' for r in summary.get('records', []))
            or list(directory.glob('*historical-check*'))):
        raise ValueError('require rejected, source-preserved Stage 1 with historical check untouched')
    expected_associations = {2, 57, 115, 171, 228, 283, 338}
    associations = summary.get('associations', [])
    if (len(associations) != 8 or {r['sequence'] for r in associations} != set(old.ADJUSTMENT)
            or {r['sequence'] for r in associations if r.get('chosen') is not None} != expected_associations
            or summary.get('skipped_adjustment_sequences') != [397]):
        raise ValueError('Stage 2 reuses exactly the seven Stage 1 associations and skipped frame 397')
    hashes = {str(summary_path): sha_file(summary_path)}
    for source, digest in summary['source_hashes'].items():
        path = Path(remap_path(source, path_mappings)).resolve(strict=True)
        verify_digest(path, digest)
        hashes[str(path)] = digest
    old_script = str(Path(old.__file__).resolve())
    if old_script not in hashes:
        raise ValueError('Stage 1 source hashes must bind the imported frozen probe; use --path-map for container paths')
    names = [f'walking-{sequence:08d}' for sequence in old.ADJUSTMENT]
    names += [f'empty-{sequence:08d}' for sequence in old.NEG_SELECTION]
    names += ['fixture-' + name for name in old.FIXTURES]
    cache_rows = {}
    for name in names:
        path, metadata_path = directory / f'cache-{name}.pt', directory / f'cache-{name}.json'
        metadata = json.loads(metadata_path.read_text())
        if (metadata.get('native_replay_regression', {}).get('passed') is not True
                or not 0 < metadata.get('tensor_bytes', 0) <= HP.max_cache_bytes
                or path.stat().st_size > metadata['tensor_bytes'] + 65536):
            raise ValueError('invalid source cache size or native replay regression')
        verify_digest(path, metadata['cache_sha256'])
        hashes[str(path)] = metadata['cache_sha256']
        hashes[str(metadata_path)] = sha_file(metadata_path)
        cache_rows[name] = metadata
    if sum(r['tensor_bytes'] for r in cache_rows.values()) > HP.max_cache_bytes:
        raise ValueError('reused cache exceeds original fixed memory/disk budget')
    extras = [directory / 'plan.json', directory / 'candidate-evaluation.json', directory / summary['candidate']['file']]
    extras += [directory / f'proposals-walking-{s:08d}.json' for s in old.ADJUSTMENT]
    extras += [directory / f'proposals-empty-{s:08d}.json' for s in old.NEG_SELECTION]
    extras += [directory / f'distillation-{name}.json' for name in old.FIXTURES]
    for path in extras:
        hashes[str(path)] = sha_file(path)
    verify_digest(directory / summary['candidate']['file'], summary['candidate']['npz_sha256'])
    return summary, hashes, cache_rows


class BoundCache(old.FrozenCache):
    def __init__(self, backend, config, output, idle_check, stage1, metadata):
        super().__init__(backend, config, output, idle_check)
        self.expected = {}
        self.metadata = metadata
        for name, value in metadata.items():
            self.paths[name] = Path(stage1) / f'cache-{name}.pt'
            self.expected[name] = value['cache_sha256']
        self.bytes = sum(row['tensor_bytes'] for row in metadata.values())

    def load(self, name):
        from scripts.bev.compare_field_modes import sha_file
        path = self.paths[name]
        if name not in self.expected:
            if path.parent != self.output:
                raise ValueError('unbound imported cache')
            self.expected[name] = sha_file(path)  # Just captured historical source.
        verify_digest(path, self.expected[name])
        value = self.backend.torch.load(path, map_location='cpu', weights_only=True, mmap=True)
        head, torch = self.backend.model.v19_head, self.backend.torch
        required = {'features', 'full_cls_scores', 'bbox_preds', 'dir_cls_preds', 'source', 'baseline'}
        if set(value) != required:
            raise ValueError('unexpected cached tensor/source schema')
        features = value['features']
        if features.ndim != 4 or features.shape[0] != 1 or features.shape[1] != head.conv_cls.in_channels:
            raise ValueError('cached CL feature shape mismatch')
        shape = features.shape[-2:]
        for key, channels in (('features', head.conv_cls.in_channels), ('full_cls_scores', 3 * head.num_anchors),
                              ('bbox_preds', 7 * head.num_anchors), ('dir_cls_preds', 2 * head.num_anchors)):
            tensor = value[key]
            if (tuple(tensor.shape) != (1, channels, *shape) or tensor.dtype != torch.float32
                    or tensor.requires_grad or not bool(torch.isfinite(tensor).all())):
                raise ValueError('invalid frozen cached tensor: ' + key)
        if name in self.metadata and value['source'] != self.metadata[name]['source']:
            raise ValueError('cached input identity differs from hash-bound source metadata')
        if value['baseline'].get('classes') != ['Pedestrian', 'Cyclist', 'Car']:
            raise ValueError('source class order mismatch')
        return value


def run(args):
    from scripts.bev.worker import configure_cpu_environment, cpu_budget_backend_factory
    budget = configure_cpu_environment()
    import numpy as np
    from calibration_system.bev.config import BevConfig, remap_path
    from calibration_system.bev.backend import CHECKPOINT_SHA256, prepare_frame
    from calibration_system.bev.adapters import Inputs
    from calibration_system.bev.geometry import Geometry
    from scripts.bev.compare_field_modes import selected_sources, require_idle, save, sha_file
    from scripts.bev.benchmark_compute import compare

    args = argparse.Namespace(**vars(args))
    for key in ('config', 'recording', 'split', 'rois', 'negatives', 'stage1', 'output'):
        setattr(args, key, Path(remap_path(str(getattr(args, key)), args.path_mappings)).resolve())
    cfg = BevConfig.from_file(args.config, path_mappings=args.path_mappings)
    if getattr(cfg, 'model_adapter_manifest', None):
        raise ValueError('source config must not load an adapter')
    cfg = replace(cfg, recording_root=str(args.recording.resolve(strict=True)), image_engine_manifest=None, image_engine_required=False)
    if cfg.recording_root != str((ROOT / old.WALKING).resolve(strict=True)):
        raise ValueError('only the original paired walking recording is authorized')
    allowed = Path(cfg.runtime_dir).resolve() / 'walking-comparison'
    out = args.output
    if out == allowed or not out.is_relative_to(allowed) or out.is_relative_to(args.stage1):
        raise ValueError('output must be a NEW directory below walking-comparison, outside Stage 1')
    previous, hashes, metadata = stage1_inputs(args.stage1, args.path_mappings)
    if previous['source_checkpoint_sha256'] != CHECKPOINT_SHA256:
        raise ValueError('unexpected Stage 1 source checkpoint')
    rois = old.validate_labels(json.loads(args.rois.read_text()), json.loads(args.negatives.read_text()))
    walking, more = selected_sources(cfg, list(old.ADJUSTMENT + old.HOLDOUT), args.split)
    hashes.update(more)
    neg_cfg = replace(cfg, recording_root=str((ROOT / old.EMPTY).resolve(strict=True)))
    negatives, more = selected_sources(neg_cfg, list(old.NEG_SELECTION + old.NEG_CHECK))
    hashes.update(more)
    for row in walking:
        if row['partition'] != rois[row['sequence']]['partition'] or row['image']['sha256'] != rois[row['sequence']]['image_sha256']:
            raise ValueError('coarse ROI differs from original split/raw image')
    for row in walking + negatives:
        negative = row in negatives
        name = ('empty' if negative else 'walking') + f'-{row["sequence"]:08d}'
        if name in metadata and row != metadata[name]['source']:
            raise ValueError('reused cache no longer matches selected paired input')
    geometry = Geometry(cfg)
    if geometry.provenance() != previous['geometry']:
        raise ValueError('source geometry differs from Stage 1')
    for path in (args.config, args.rois, args.split, args.negatives, Path(__file__), geometry.path, geometry.evidence_path):
        hashes[str(Path(path).resolve())] = sha_file(path)
    report = dict(schema='bev-weak-head-refinement-v1', stage='experimental', protocol=asdict(PROTOCOL),
                  completed=False, training_performed=False, accepted=False, machine_gates_passed=False, deployed=False,
                  source_fixture_review_passed=False, review_required=True, ground_truth_3d=False,
                  evaluation_scope='historical_2d_only; already historically seen and correlated; no 3D AP',
                  stage1_directory=str(args.stage1), stage1_remains_rejected=True,
                  source_checkpoint_sha256=CHECKPOINT_SHA256,
                  source_model_state_sha256=previous['source_model_state_sha256'],
                  source_pedestrian_weights_sha256=previous['source_pedestrian_weights_sha256'],
                  hyperparameters={k: v for k, v in asdict(HP).items() if k not in ('max_fixture_logit_mse', 'max_fixture_logit_abs')},
                  optimizer=dict(type='Adam', betas=[.9, .999], eps=1e-8, weight_decay=0.),
                  initialization='original frozen source Pedestrian rows; zero delta; no Stage 1 warm start',
                  frozen='all original model tensors remain exact; fit separate CPU delta only; every bias/other class/box/direction frozen',
                  cache_policy='nineteen source caches hash-verified; no adjustment/negative-selection/fixture feature forwards',
                  association_policy='reuse exactly seven Stage 1 weak source associations; 397 skipped in fit and included in 8/8 evaluation',
                  distillation_policy='same five fixtures and exact Stage 1 sampled anchor IDs, same loss weights',
                  source_gate_policy='one-to-one Car/Cyclist >=.3 same class/box and score tolerance .002; retain every original Pedestrian >=.3; every additional visible Pedestrian must match a distinct original Pedestrian >=.1 by tight 3D geometry; Main image review still required',
                  dense_logit_mse_and_max='diagnostics only; no absolute drift acceptance cutoff',
                  selection_policy='one fixed candidate; >=4/8 and strict improvement; six negative frames each cannot gain candidates; visible nonpedestrian outputs preserved',
                  check_policy='only if source functional gates and selection pass; one candidate, once on four historical ROIs and six negatives; >=3/4 and strict improvement; per-frame negatives cannot increase; no refit',
                  source_hashes=hashes, associations=previous['associations'], positive_association_count=7,
                  skipped_adjustment_sequences=[397], records=[], fixture_checks=[])
    out.mkdir(parents=True, exist_ok=False)
    save(out / 'plan.json', report)
    if args.plan_only:
        return report
    backend, initial_state = None, None
    try:
        if not cfg.device.startswith('cuda:'):
            raise ValueError('actual native evaluation requires managed CUDA; plan-only is CPU safe')
        report['idle_ack'] = require_idle(cfg)
        backend = cpu_budget_backend_factory(budget)(cfg, 'CL')
        torch, model = backend.torch, backend.model
        model.requires_grad_(False).eval()
        head = model.v19_head
        if (model.mode != 'CL' or model.head is not head or head.num_classes != 3 or not head.use_sigmoid_cls
                or head.box_code_size != 7 or not head.use_direction_classifier
                or head.conv_cls.weight.dtype != torch.float32 or head.conv_cls.bias is None
                or tuple(head.conv_cls.kernel_size) != (1, 1) or head.conv_cls.groups != 1
                or head.conv_cls.out_channels != 3 * head.num_anchors or head.prior_generator.num_levels != 1
                or dict(head.test_cfg) != previous['native_test_cfg']):
            raise ValueError('source head/native postprocessing contract differs from Stage 1')
        initial_state = old.state_sha(model)
        if initial_state != previous['source_model_state_sha256']:
            raise ValueError('loaded source model state differs from Stage 1')
        source_rows = head.conv_cls.weight[0::3].detach().cpu().contiguous().clone()
        if old.row_bytes_sha(source_rows.numpy()) != previous['source_pedestrian_weights_sha256']:
            raise ValueError('source Pedestrian row hash mismatch')
        cache = BoundCache(backend, cfg, out, lambda: require_idle(cfg), args.stage1, metadata)
        from mmdet3d.structures import limit_period
        positives, negative_samples, teachers = [], [], []
        chosen_positive, chosen_negative = [], []
        for association in previous['associations']:
            name = f'walking-{association["sequence"]:08d}'
            chosen = association['chosen']
            chosen_positive.append(chosen)
            if chosen is None:
                continue
            value = cache.load(name)
            proposals = old.decode_source_proposals(head, value, limit_period)
            current = next((p for p in proposals if p['flat_anchor_index'] == chosen['flat_anchor_index']), None)
            if (current is None or current['source_logits'] != chosen['source_logits']
                    or not box_equal(current['decoded_box'], chosen['decoded_box'])):
                raise ValueError('cached weak-positive proposal identity changed')
            positives.append(old.sparse_samples(value, [chosen['flat_anchor_index']]))
        for sequence in old.NEG_SELECTION:
            path = args.stage1 / f'proposals-empty-{sequence:08d}.json'
            chosen = json.loads(path.read_text())['chosen']
            chosen_negative.append(chosen)
            value = cache.load(f'empty-{sequence:08d}')
            proposals = old.decode_source_proposals(head, value, limit_period)
            if chosen != old.negative_proposals(proposals, geometry):
                raise ValueError('cached image-negative proposal identities changed')
            if chosen:
                negative_samples.append(old.sparse_samples(value, [p['flat_anchor_index'] for p in chosen]))
        old.require_associations(chosen_positive, chosen_negative, HP)
        for name in old.FIXTURES:
            value = cache.load('fixture-' + name)
            record = json.loads((args.stage1 / f'distillation-{name}.json').read_text())
            ids = record['flat_anchor_indices']
            if not record['source_regression']['passed'] or ids != old.fixture_sample_ids(value, HP):
                raise ValueError('source fixture/distillation sample identity changed')
            reference = json.loads((Path(cfg.bundle_dir) / 'fixtures' / name / 'reference_CL.json').read_text())
            if not compare(value['baseline'], reference)['passed']:
                raise ValueError('cached source fixture differs from original numeric reference')
            teachers.append(old.sparse_samples(value, ids))
        candidate_rows, history = old.fit_rows(source_rows, positives, negative_samples, teachers, lambda: require_idle(cfg), HP)
        report.update(training_performed=True, fit_history=history)
        report['candidate'] = dict(old.write_candidate(out / 'candidate-pedestrian-weights.npz', source_rows, candidate_rows),
                                   stage='experimental', accepted=False, deployed=False,
                                   source_checkpoint_sha256=CHECKPOINT_SHA256, source_model_state_sha256=initial_state)
        with np.load(out / report['candidate']['file'], allow_pickle=False) as arrays:
            if arrays.files != ['pedestrian_weights']:
                raise ValueError('invalid candidate NPZ schema')
            candidate_rows = torch.from_numpy(arrays['pedestrian_weights'].copy())
        promotions = []
        for name in old.FIXTURES:
            value = cache.load('fixture-' + name)
            logits = old.candidate_logits(value, source_rows, candidate_rows, cfg.device, head.conv_cls)
            diff = (logits[:, 0::3].cpu() - value['full_cls_scores'][:, 0::3]).float()
            candidate = cache.predict(value, source_rows, candidate_rows)
            gate = source_functional_gate(value['baseline'], candidate)
            check = dict(fixture=name, **gate, dense_logit_mse=float(diff.square().mean()),
                         dense_logit_max_abs=float(diff.abs().max()), dense_drift_is_diagnostic_only=True,
                         raw_nonpedestrian_outputs_exact=old.other_classes_equal(value['baseline'], candidate))
            report['fixture_checks'].append(check)
            promotions.extend(dict(fixture=name, **p) for p in gate['newly_promoted_pedestrians'])
            save(out / f'fixture-check-{name}.json', dict(check, baseline=value['baseline'], candidate=candidate))
        save(out / 'source-fixture-review-required.json', dict(source_fixture_review_passed=False,
             review_required=True, scope='all five source fixtures, including every newly promoted Pedestrian',
             fixture_frame_files=[str(Path(cfg.bundle_dir) / 'fixtures' / name / 'frame.json') for name in old.FIXTURES],
             candidate_npz_sha256=report['candidate']['npz_sha256'], promotions=promotions))

        def evaluate(rows, phase):
            records = []
            for row, negative in rows:
                name = ('empty' if negative else 'walking') + f'-{row["sequence"]:08d}'
                value = cache.load(name)
                prediction = cache.predict(value, source_rows, candidate_rows)
                roi = None if negative else rois[row['sequence']]
                preserved = source_functional_gate(value['baseline'], prediction, include_pedestrians=False)
                result = dict(sequence=row['sequence'], kind='image_negative' if negative else 'operator_roi', phase=phase,
                              baseline=old.metrics(value['baseline'], geometry, roi, HP),
                              candidate=old.metrics(prediction, geometry, roi, HP),
                              visible_nonpedestrian_preserved=preserved['passed'])
                records.append(result)
                save(out / f'{phase}-{name}.json', dict(result, source_preservation=preserved,
                                                       baseline_prediction=value['baseline'], candidate_prediction=prediction))
            report['records'].extend(records)
            return records

        selection_rows = [(r, False) for r in walking if r['sequence'] in old.ADJUSTMENT]
        selection_rows += [(r, True) for r in negatives if r['sequence'] in old.NEG_SELECTION]
        selection = evaluate(selection_rows, 'selection')
        report['source_functional_gates_passed'] = all(c['passed'] for c in report['fixture_checks'])
        report['selection_passed'] = comparison_passes(selection, 'selection')
        if not report['source_functional_gates_passed'] or not report['selection_passed']:
            report['rejection'] = 'Fixed Stage 2 candidate fails functional source or selection gates; historical check untouched.'
        else:
            report['selected_once'] = report['candidate']['npz_sha256']
            save(out / 'historical-check-started.json', dict(selected_once=report['selected_once'], no_refit=True,
                                                           note='one check only; correlated, already historically seen 2D data'))
            check_rows = [(r, False) for r in walking if r['sequence'] in old.HOLDOUT]
            check_rows += [(r, True) for r in negatives if r['sequence'] in old.NEG_CHECK]
            for row, negative in check_rows:
                config = neg_cfg if negative else cfg
                frame = Inputs(config, time.monotonic).recorded(row['relative'])
                if frame.request != row['request'] or frame.cloud_identity['sha256'] != row['cloud']['sha256']:
                    raise ValueError('historical paired input identity changed')
                if not negative and rois[row['sequence']]['original_size'] != [frame.image_bgr.shape[1], frame.image_bgr.shape[0]]:
                    raise ValueError('historical ROI image dimensions differ')
                prepared = prepare_frame(frame, geometry, 'CL')
                name = ('empty' if negative else 'walking') + f'-{row["sequence"]:08d}'
                cache.capture(name, lambda: backend.predict(prepared, frame, geometry), row)
            report['historical_check_passed'] = comparison_passes(evaluate(check_rows, 'historical-check'), 'historical-check')
            report['machine_gates_passed'] = report['historical_check_passed']
            if not report['machine_gates_passed']:
                report['rejection'] = 'Single historical check failed; no retry or refit.'
            else:
                report['pending_review'] = 'Machine gates passed; Main must review five source fixtures and newly promoted Pedestrians before acceptance.'
        report['completed'] = True
    except Exception as exc:
        report.update(completed=False, accepted=False, machine_gates_passed=False, error=f'{type(exc).__name__}: {exc}')
        raise
    finally:
        try:
            if backend is not None and initial_state is not None:
                preserved = old.state_sha(backend.model) == initial_state
                report['frozen_model_state_exact'] = preserved
                if not preserved or any(p.requires_grad or p.grad is not None for p in backend.model.parameters()):
                    raise ValueError('original model state/gradient invariant violated')
            changed = [p for p, digest in hashes.items() if sha_file(p) != digest]
            report['source_preservation_verified'] = not changed
            if changed:
                raise ValueError('Stage 1/source files changed during refinement: ' + repr(changed))
        except Exception as exc:
            report.update(completed=False, machine_gates_passed=False, preservation_error=f'{type(exc).__name__}: {exc}')
            raise
        finally:
            if report.get('candidate'):
                save(out / 'candidate-evaluation.json', dict(report['candidate'], machine_gates_passed=report['machine_gates_passed'],
                     source_fixture_review_passed=False, evaluation_scope=report['evaluation_scope'],
                     protocol=report['protocol'], hyperparameters=report['hyperparameters']))
            if backend is not None:
                backend.close()
            save(out / 'summary.json', report)
    return report


def main(argv=None):
    p = old.parser()
    p.description = __doc__
    p.add_argument('--stage1', type=Path, default=ROOT / 'data/bev/runtime/walking-comparison/weak-head-20261110')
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
