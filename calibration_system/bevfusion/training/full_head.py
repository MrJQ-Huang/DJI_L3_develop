"""Official L model.loss training, isolated in-memory head, no deployment.

No Torch/MMCV import until the CPU complete-data gate and GPU lock pass.
"""
import hashlib
import json
from pathlib import Path
import random
import sys
import time
from types import MethodType, SimpleNamespace

from .contract import ROOT, NATIVE_CLASSES, apply_freeze_policy, sha_file
from .data import POINT_RANGE, read_points, verify_hashes
from .native import _cpu, runtime_identity


def source_identity(config):
    """CPU hashes of source/config/pretrained base before any model is built."""
    source = ROOT / config['source_dir']
    path = ROOT / config['model_manifest']
    manifest = json.loads(path.read_text())
    if (manifest.get('schema') != 'agps-official-bevfusion-model-v1'
            or manifest.get('source_commit') != config['source_commit']):
        raise ValueError('official source/manifest identity mismatch')
    artifact = manifest['models']['L']
    if artifact['checkpoint']['sha256'] != '2628f933277774e194932815ea1a5d66a0bd9f69ebc8d9040e8c92760bb6652e':
        raise ValueError('only the fixed official pretrained L checkpoint is supported')
    refs = {str(path): sha_file(path), str(source / artifact['config']): artifact['config_sha256'],
            str(ROOT / artifact['checkpoint']['path']): artifact['checkpoint']['sha256']}
    refs.update({str(source / relative): digest for relative, digest in manifest['runtime_files'].items()})
    # Inference manifests may omit loss-side imports: bind all local Python
    # sources used by native losses/structures/assigners, not only inference.
    for folder in (source / 'projects/BEVFusion', source / 'mmdet3d'):
        for file in sorted(folder.rglob('*.py')):
            refs.setdefault(str(file), sha_file(file))
    verify_hashes(refs)
    return refs


def set_training_mode(model, torch):
    # Keep every frozen feature module in eval (including native voxel budget).
    model.eval()
    model.training = True
    model.bbox_head.train()
    for module in model.modules():
        if isinstance(module, torch.nn.modules.batchnorm._BatchNorm):
            module.eval()


def configure_head_only(model, torch):
    """Full learned head including dense heatmap/regression; freeze BN and vel."""
    policy = apply_freeze_policy(model, ['bbox_head.*'])
    for name, module in model.named_modules():
        if isinstance(module, torch.nn.modules.batchnorm._BatchNorm):
            for parameter in module.parameters(recurse=False):
                parameter.requires_grad_(False)
    for name, parameter in model.named_parameters():
        if name.startswith('bbox_head.prediction_heads.') and '.vel.' in name:
            parameter.requires_grad_(False)
    head = model.bbox_head
    if (head.num_classes != 10 or head.bbox_coder.code_size != 10 or head.train_cfg is None
            or head.train_cfg['point_cloud_range'] != POINT_RANGE
            or not hasattr(head, 'bbox_assigner') or not hasattr(head, 'bbox_sampler')):
        raise ValueError('official native head train_cfg/coder/assigner contract mismatch')
    weights = list(head.train_cfg['code_weights'])
    if len(weights) != 10:
        raise ValueError('native bbox code weights must have 10 entries')
    # Seven physical box values are GT. The final two coder placeholders have
    # zero loss weight; they are NOT stationary velocity ground truth.
    head.train_cfg['code_weights'] = weights[:8] + [0., 0.]
    set_training_mode(model, torch)
    policy.update(trainable=[n for n, p in model.named_parameters() if p.requires_grad],
                  frozen=[n for n, p in model.named_parameters() if not p.requires_grad],
                  bn_policy='all BN buffers and affine parameters frozen/eval',
                  velocity_supervised=False, code_weights=head.train_cfg['code_weights'],
                  backbone_precision='fp32 no_grad eval', voxelization='original native, eval max_voxels')
    return policy


class EmptyGTAssigner:
    """Fix upstream empty-GT None overlaps at this instance only, no fake box.

    Upstream HungarianAssigner3D returns None max_overlaps for zero GT, but
    official get_targets_single immediately torch.clamps max_overlaps. The
    correct overlap vector is zeros, keeping upstream background assignment.
    Nonempty assignment and every official loss remain unchanged.
    """
    def __init__(self, original):
        self.original = original

    def assign(self, bboxes, gt_bboxes, *args, **kwargs):
        result = self.original.assign(bboxes, gt_bboxes, *args, **kwargs)
        if len(gt_bboxes) == 0 and result.max_overlaps is None:
            result.max_overlaps = bboxes.new_zeros(len(bboxes))
        return result


def state_digest(model, *, trainable):
    selected = {name for name, p in model.named_parameters() if p.requires_grad}
    h = hashlib.sha256()
    for name, value in sorted(model.state_dict().items()):
        if (name in selected) == trainable:
            cpu = value.detach().cpu().contiguous()
            h.update(json.dumps([name, list(cpu.shape), str(cpu.dtype)]).encode())
            h.update(cpu.numpy().tobytes())
    return h.hexdigest()


def frozen_digest(model):
    return state_digest(model, trainable=False)


def make_sample(backend, boxes, labels, metadata):
    from mmengine.structures import InstanceData
    torch = backend.torch
    physical = torch.tensor(boxes, device=backend.device, dtype=torch.float32).reshape(-1, 7)
    # Explicit coder placeholders, excluded by code_weights and velocity freeze.
    coded = torch.cat((physical, physical.new_zeros((len(physical), 2))), 1)
    sample = backend.sample_type(metainfo=dict(box_type_3d=backend.box_type, **metadata))
    sample.gt_instances_3d = InstanceData(
        bboxes_3d=backend.box_type(coded, box_dim=9, origin=(.5, .5, 0.)),
        labels_3d=torch.tensor(labels, dtype=torch.long, device=backend.device))
    return sample


def loss_contract(losses, model, torch):
    if ('loss_heatmap' not in losses or not any(k.endswith('loss_bbox') for k in losses)
            or not any(k.endswith('loss_cls') for k in losses)):
        raise RuntimeError('official dense heatmap/classification/regression losses missing')
    if any(not bool(torch.isfinite(v).all()) for v in losses.values()):
        raise RuntimeError('nonfinite native head loss/diagnostic')
    loss, logs = model.parse_losses(losses)
    if not loss.requires_grad or not bool(torch.isfinite(loss)):
        raise RuntimeError('native loss did not retain a finite gradient graph')
    return loss, dict(logs)


def _checkpoint(output, name, model, optimizer, scaler, config, plan, policy, coverage, step, torch, *, synthetic, official_demo=False):
    value = dict(schema='bevfusion-native-full-head-checkpoint-v1',
                 scope=('official_nuscenes_demo_loss_smoke' if official_demo else
                        'synthetic_official_head_loss_smoke' if synthetic else 'complete_full_frame_native_head_fit'),
                 head_state_dict=_cpu(model.bbox_head.state_dict(), torch),
                 optimizer=_cpu(optimizer.state_dict(), torch), scaler=scaler.state_dict(),
                 torch_rng_state=torch.get_rng_state(), cuda_rng_state=torch.cuda.get_rng_state(),
                 config=config, plan=plan, freeze_policy=policy, pretrained_base=coverage, step=step,
                 formal_training_performed=not (synthetic or official_demo),
                 public_data_optimizer_step_performed=official_demo, deployable=False, automatic_deployment=False,
                 velocity_supervised=False)
    path = Path(output) / name
    with path.open('xb') as stream:
        torch.save(value, stream)
    return dict(path=name, sha256=sha_file(path), deployable=False)


def train_native_head(config, plan, output, idle_check, *, synthetic=False, official_demo=False):
    """Real native model.loss for fit; synthetic mode exercises official head.loss.

    Historical validation losses are diagnostics only, evaluated after the one
    fixed run. They do not select steps/candidates or imply independent 3D AP.
    """
    if config['schema'] != 'bevfusion-native-full-head-config-v1':
        raise ValueError('native-full-head config required')
    if synthetic and official_demo:
        raise ValueError('choose synthetic head features OR original official demo sensor data')
    diagnostic = synthetic or official_demo
    if not diagnostic and (not plan['ready_for_fit'] or plan['data_identity'].get('kind') != 'complete_native_full_frames'):
        raise ValueError('complete full-frame CPU data gate failed; no model loaded')
    import torch
    from calibration_system.bevfusion.backend import OfficialBackend
    if not torch.cuda.is_available():
        raise RuntimeError('managed CUDA training runtime required')
    idle_check()
    torch.cuda.set_device(config['device'])
    torch.manual_seed(config['seed'])
    backend = OfficialBackend(SimpleNamespace(source_dir=str(ROOT / config['source_dir']),
        model_manifest=str(ROOT / config['model_manifest']), device=config['device']), mode='L')
    model = backend.model
    original_extract = model.extract_feat
    original_assigner = model.bbox_head.bbox_assigner
    output = Path(output)
    records, checkpoints = [], []
    try:
        voxel = model.pts_voxel_layer
        native_voxel_module = 'projects.BEVFusion.bevfusion.ops.voxel.voxelize'
        if (type(voxel).__module__ != native_voxel_module
                or getattr(getattr(voxel.forward, '__func__', None), '__module__', None) != native_voxel_module):
            raise ValueError('training qualification requires the original native voxelizer')
        policy = configure_head_only(model, torch)
        model.bbox_head.bbox_assigner = EmptyGTAssigner(original_assigner)

        def frozen_features(_self, *args, **kwargs):
            with torch.no_grad(), torch.autocast('cuda', enabled=False):
                return original_extract(*args, **kwargs)

        model.extract_feat = MethodType(frozen_features, model)
        frozen_before = frozen_digest(model)
        trainable_before = state_digest(model, trainable=True)
        identity = runtime_identity(torch)
        identity['native_model_operator_files'] = {str(Path(module.__file__).resolve()): sha_file(module.__file__)
            for name, module in list(sys.modules.items())
            if name.startswith('projects.BEVFusion.') and (getattr(module, '__file__', '') or '').endswith('.so')}
        for name, value in (('environment.json', identity), ('head-policy.json', policy)):
            with (output / name).open('x') as stream:
                json.dump(value, stream, indent=2, allow_nan=False)
        parameters = [p for p in model.parameters() if p.requires_grad]
        optimizer = torch.optim.AdamW(parameters, lr=config['learning_rate'], weight_decay=config['weight_decay'])
        scaler = torch.amp.GradScaler('cuda', init_scale=config['initial_scale'], enabled=config['amp'])
        if synthetic:
            head = model.bbox_head
            shape = (1, head.in_channels, head.test_cfg['grid_size'][1] // head.test_cfg['out_size_factor'],
                     head.test_cfg['grid_size'][0] // head.test_cfg['out_size_factor'])
            feature = torch.randn(shape, device=config['device']) * .1
            from .native import _tensor_sha
            synthetic_identity = dict(kind='synthetic_official_head_features_and_boxes', feature_shape=list(shape),
                feature_sha256=_tensor_sha(feature), labels_created_for_real_frames=False,
                boxes=[[0., 0., -1., .7, .7, 1.7, 0.], [5., 5., -1., 4., 1.8, 1.6, .2]], labels=[8, 0])
            sample = make_sample(backend, synthetic_identity['boxes'], synthetic_identity['labels'],
                                 dict(sample_idx='synthetic_native_head_only'))
            training, steps = [], 1
        elif official_demo:
            from .official_demo import load_official_demo, pad_unsupervised_velocity
            demo_points, sample, demo_identity = load_official_demo(config, torch)
            if demo_identity['source_hashes'] != plan['data_identity']['source_hashes']:
                raise ValueError('official demo sources changed after CPU plan')
            pad_unsupervised_velocity(sample, torch)
            points, sample = demo_points.to(config['device']), sample.to(config['device'])
            plan = dict(plan, data_identity=demo_identity)
            with (output / 'demo-source.json').open('x') as stream:
                json.dump(demo_identity, stream, indent=2, allow_nan=False)
            training, steps = [], 1
        else:
            dataset = plan['data_identity']
            verify_hashes(dataset['source_hashes'])
            training = [f for f in dataset['frames'] if f['role'] == 'training']
            steps = config['steps']
        order, rng = [], random.Random(config['seed'])
        with (output / 'progress.jsonl').open('x') as progress:
            for step in range(steps):
                idle_check()
                set_training_mode(model, torch)
                if not diagnostic:
                    if not order:
                        order = list(range(len(training))); rng.shuffle(order)
                    frame = training[order.pop()]
                    verify_hashes(frame['source_hashes'])
                    points = torch.from_numpy(read_points(frame['points_path'])).to(config['device'])
                    sample = make_sample(backend, frame['boxes'], frame['labels'],
                        dict(sample_idx=frame['frame_id'], scene=frame['scene'], supervision_scope='full_frame'))
                optimizer.zero_grad(set_to_none=True)
                torch.cuda.synchronize()
                start = time.perf_counter()
                with torch.autocast('cuda', dtype=torch.float16, enabled=config['amp']):
                    if synthetic:
                        losses = model.bbox_head.loss([feature], [sample])
                    else:
                        losses = model.loss(dict(points=[points]), [sample])
                    loss, logs = loss_contract(losses, model, torch)
                scaler.scale(loss).backward()
                scaler.unscale_(optimizer)
                groups = dict(heatmap=0., regression=0., classification=0.)
                missing = []
                for name, parameter in model.named_parameters():
                    if not parameter.requires_grad:
                        if parameter.grad is not None:
                            raise RuntimeError('frozen parameter acquired a gradient: ' + name)
                        continue
                    if parameter.grad is None:
                        missing.append(name); continue
                    if not bool(torch.isfinite(parameter.grad).all()):
                        raise RuntimeError('nonfinite native head gradient: ' + name)
                    norm = float(parameter.grad.norm())
                    if name.startswith('bbox_head.heatmap_head.'):
                        groups['heatmap'] += norm
                    if name.startswith('bbox_head.prediction_heads.'):
                        if any('.' + key + '.' in name for key in ('center', 'height', 'dim', 'rot')):
                            groups['regression'] += norm
                        elif '.heatmap.' in name:
                            groups['classification'] += norm
                # Full-frame empty GT legitimately has no regression gradient.
                has_positive = diagnostic or bool(frame['boxes'])
                if groups['heatmap'] <= 0 or groups['classification'] <= 0 or (has_positive and groups['regression'] <= 0):
                    raise RuntimeError('native dense heatmap/classification/regression gradient missing: ' + str(groups))
                grad_norm = float(torch.nn.utils.clip_grad_norm_(parameters, config['gradient_clip'], error_if_nonfinite=True))
                scale = float(scaler.get_scale())
                scaler.step(optimizer); scaler.update()
                if float(scaler.get_scale()) < scale:
                    raise RuntimeError('GradScaler overflow/skipped optimizer step')
                torch.cuda.synchronize()
                event = 'official_demo_loss_step' if official_demo else 'synthetic_head_loss_step' if synthetic else 'native_fit_step'
                record = dict(event=event, step=step + 1,
                    scene='official_nuscenes_demo' if official_demo else None if synthetic else frame['scene'],
                    frame_id=str(demo_identity['sample_idx']) if official_demo else None if synthetic else frame['frame_id'],
                    losses=logs, gradient_groups=groups, parameters_without_gradient=missing,
                    preclip_grad_norm=grad_norm, grad_scaler_scale=float(scaler.get_scale()),
                    elapsed_ms=(time.perf_counter() - start) * 1000)
                records.append(record); progress.write(json.dumps(record, allow_nan=False) + '\n'); progress.flush()
                if not diagnostic and (step + 1) % config['checkpoint_interval'] == 0 and step + 1 < steps:
                    checkpoints.append(_checkpoint(output, f'head-step-{step + 1:06d}.pt', model, optimizer, scaler,
                        config, plan, policy, backend.coverage, step + 1, torch, synthetic=False))
        validation = []
        if not diagnostic:
            model.eval()
            for frame in dataset['frames']:
                if frame['role'] != 'historical_validation_seen':
                    continue
                idle_check(); verify_hashes(frame['source_hashes'])
                points = torch.from_numpy(read_points(frame['points_path'])).to(config['device'])
                sample = make_sample(backend, frame['boxes'], frame['labels'], dict(sample_idx=frame['frame_id']))
                with torch.no_grad(), torch.autocast('cuda', dtype=torch.float16, enabled=config['amp']):
                    losses = model.loss(dict(points=[points]), [sample])
                    if any(not bool(torch.isfinite(v).all()) for v in losses.values()):
                        raise RuntimeError('nonfinite native historical validation loss')
                    _, logs = model.parse_losses(losses)
                validation.append(dict(scene=frame['scene'], frame_id=frame['frame_id'], losses=dict(logs)))
            verify_hashes(dataset['source_hashes'])
        elif official_demo:
            verify_hashes(demo_identity['source_hashes'])
        frozen_after = frozen_digest(model)
        if frozen_before != frozen_after:
            raise RuntimeError('frozen backbone/BN/velocity state changed')
        trainable_after = state_digest(model, trainable=True)
        if trainable_before == trainable_after:
            raise RuntimeError('optimizer did not change the native head weights')
        checkpoint_name = 'official-demo-smoke.pt' if official_demo else 'synthetic-head-smoke.pt' if synthetic else 'native-head-final.pt'
        checkpoints.append(_checkpoint(output, checkpoint_name,
            model, optimizer, scaler, config, plan, policy, backend.coverage, steps, torch,
            synthetic=synthetic, official_demo=official_demo))
        return dict(passed=True, formal_training_performed=not diagnostic,
            public_data_optimizer_step_performed=official_demo, sensor_model_loss_performed=not synthetic,
            local_adaptation_performed=not diagnostic, synthetic_official_head_loss_performed=synthetic,
            runtime_identity=identity, source_model=backend.coverage, freeze_policy=policy, steps=records,
            frozen_state_sha256=frozen_before, frozen_state_preserved=True, checkpoints=checkpoints,
            trainable_state_before_sha256=trainable_before, trainable_state_after_sha256=trainable_after,
            data_identity=demo_identity if official_demo else synthetic_identity if synthetic else dataset,
            historical_validation_seen=validation, independent_qa=False, accepted=False, automatic_deployment=False,
            empty_gt_assignment_fix='None overlaps -> zero overlaps on truly empty full frames only')
    finally:
        model.extract_feat = original_extract
        model.bbox_head.bbox_assigner = original_assigner
        backend.close()
