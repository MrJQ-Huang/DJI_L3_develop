"""Lazy GPU qualification tools; no official model/checkpoint is loaded/trained."""
import copy
import hashlib
import importlib
import inspect
import json
from pathlib import Path
import time

from .contract import apply_freeze_policy, sha_file


def masked_mean_loss(losses, supervised_mask):
    """Loss primitive only, NOT an integration with the official assigner.

    Unknown positions never participate in reduction. No supervised elements
    raises before backward; no all-background/empty-label fallback exists.
    """
    if losses.shape != supervised_mask.shape or supervised_mask.dtype.__str__() != 'torch.bool':
        raise ValueError('same-shape boolean supervision mask required')
    selected = losses[supervised_mask]
    if not selected.numel():
        raise ValueError('no explicitly supervised elements; skip instead of manufacturing background')
    return selected.mean()


def _cpu(value, torch):
    if isinstance(value, torch.Tensor):
        return value.detach().cpu().clone()
    if isinstance(value, dict):
        return {key: _cpu(v, torch) for key, v in value.items()}
    if isinstance(value, list):
        return [_cpu(v, torch) for v in value]
    if isinstance(value, tuple):
        return tuple(_cpu(v, torch) for v in value)
    return copy.deepcopy(value)


def _tensor_sha(value):
    cpu = value.detach().cpu().contiguous()
    digest = hashlib.sha256(json.dumps([list(cpu.shape), str(cpu.dtype)]).encode())
    digest.update(cpu.numpy().tobytes())
    return digest.hexdigest()


def runtime_identity(torch):
    import mmcv
    import mmengine
    from mmcv.ops import sparse_conv, sparse_functional, sparse_ops
    extension = importlib.import_module('mmcv._ext')
    files = {}
    for module in (sparse_conv, sparse_functional, sparse_ops, extension):
        path = Path(module.__file__).resolve()
        files[str(path)] = sha_file(path)
    return dict(torch=torch.__version__, cuda=torch.version.cuda, mmcv=mmcv.__version__,
                mmengine=mmengine.__version__, gpu=torch.cuda.get_device_name(),
                compute_capability=list(torch.cuda.get_device_capability()), operator_files=files,
                native_backward_python_present=all(hasattr(sparse_functional, name) for name in
                    ('SparseConvFunction', 'SubMConvFunction')),
                native_indice_conv_backward_callable=callable(getattr(sparse_ops, 'indice_conv_backward', None)))


def qualify_sparse_backward(torch, device, idle_check):
    """FP32 native vs dense values/input-gradient/filter-gradient, two kernels."""
    from mmcv.ops import SparseConvTensor, SparseConv3d, SubMConv3d
    shape = (7, 9, 11)
    cpu = torch.cartesian_prod(torch.arange(1, 6, 2), torch.arange(1, 8, 2), torch.arange(1, 10, 2)).int()
    coords = torch.cat((torch.zeros(len(cpu), 1, dtype=torch.int32), cpu), 1).to(device)
    records = []
    for name, kind, stride in (('submanifold', SubMConv3d, 1), ('strided', SparseConv3d, 2)):
        idle_check()
        layer = kind(2, 3, 3, stride=stride, padding=1, bias=False).to(device)
        with torch.no_grad():
            layer.weight.normal_(mean=0, std=.1)
        features = (torch.randn(len(coords), 2, device=device) / 10).detach().requires_grad_()
        dense_features = features.detach().clone().requires_grad_()
        dense_weight = layer.weight.detach().clone().requires_grad_()
        with torch.autocast(device_type='cuda', enabled=False):
            native = layer(SparseConvTensor(features, coords, list(shape), 1))
            dense = torch.zeros(1, 2, *shape, device=device)
            ids = coords.long()
            dense[ids[:, 0], :, ids[:, 1], ids[:, 2], ids[:, 3]] = dense_features
            reference = torch.nn.functional.conv3d(dense, dense_weight.permute(4, 3, 0, 1, 2).contiguous(),
                                                    stride=stride, padding=1)
            occupied = torch.zeros(1, 1, *shape, device=device)
            occupied[ids[:, 0], :, ids[:, 1], ids[:, 2], ids[:, 3]] = 1
            expected_ids = (coords if stride == 1 else torch.nonzero(torch.nn.functional.conv3d(
                occupied, torch.ones(1, 1, 3, 3, 3, device=device), stride=stride, padding=1)[:, 0] > 0).int())
            coordinate_sets_equal = {tuple(row) for row in native.indices.cpu().tolist()} == {tuple(row) for row in expected_ids.cpu().tolist()}
            index = native.indices.long()
            wanted = reference[index[:, 0], :, index[:, 1], index[:, 2], index[:, 3]]
            weights = torch.linspace(.3, 1.3, native.features.numel(), device=device).reshape_as(native.features)
            (native.features * weights).square().mean().backward()
            (wanted * weights).square().mean().backward()
        checks = {}
        for key, actual, expected in (('forward', native.features, wanted), ('input_gradient', features.grad, dense_features.grad),
                                      ('filter_gradient', layer.weight.grad, dense_weight.grad)):
            if actual is None or expected is None:
                raise RuntimeError('native sparse backward did not return ' + key)
            finite = bool(torch.isfinite(actual).all() and torch.isfinite(expected).all())
            checks[key] = dict(max_abs=float((actual - expected).abs().max()), finite=finite,
                               passed=finite and bool(torch.allclose(actual, expected, atol=1e-5, rtol=1e-3)))
        record = dict(case=name, coordinate_sets_equal=coordinate_sets_equal, checks=checks,
                      passed=coordinate_sets_equal and all(c['passed'] for c in checks.values()))
        records.append(record)
        if not record['passed']:
            raise RuntimeError('native sparse forward/backward differs from dense reference: ' + json.dumps(record))
    return records


def backward_smoke(config, plan, output, idle_check):
    """Actual CUDA only; caller coordinates GPU. Failure never reports a fit."""
    import torch
    from mmcv.ops import SparseConvTensor, SparseConv3d, SubMConv3d
    if not config['device'].startswith('cuda:') or not torch.cuda.is_available():
        raise RuntimeError('native sparse backward smoke requires the managed CUDA runtime')
    device = torch.device(config['device'])
    torch.cuda.set_device(device)
    torch.manual_seed(config['seed'])
    torch.backends.cuda.matmul.allow_tf32 = False
    torch.backends.cudnn.allow_tf32 = False
    torch.backends.cudnn.benchmark = False
    identity = runtime_identity(torch)
    qualifications = qualify_sparse_backward(torch, device, idle_check)

    class SmokeNet(torch.nn.Module):
        def __init__(self):
            super().__init__()
            self.sparse_subm = SubMConv3d(2, 4, 3, padding=1, bias=False, indice_key='smoke_subm')
            self.sparse_stride = SparseConv3d(4, 3, 3, stride=2, padding=1, bias=False, indice_key='smoke_stride')
            self.readout = torch.nn.Linear(3, 2)

        def forward(self, features, coords):
            # MMCV custom ops are not assumed to support FP16 autocast/backward.
            with torch.autocast(device_type='cuda', enabled=False):
                sparse = SparseConvTensor(features.float(), coords, config['spatial_shape'], 1)
                sparse = self.sparse_stride(self.sparse_subm(sparse))
            return self.readout(sparse.features), sparse.indices

    model = SmokeNet().to(device).train()
    freeze = apply_freeze_policy(model, config['trainable_patterns'])
    frozen_before = {n: p.detach().clone() for n, p in model.named_parameters() if not p.requires_grad}
    before = {n: p.detach().clone() for n, p in model.named_parameters() if p.requires_grad}
    optimizer = torch.optim.AdamW([p for p in model.parameters() if p.requires_grad], lr=config['learning_rate'], weight_decay=0.)
    scaler = torch.amp.GradScaler('cuda', enabled=config['amp'], init_scale=config['initial_scale'])
    coords_cpu = torch.cartesian_prod(*[torch.arange(1, extent - 1, 2) for extent in config['spatial_shape']]).int()
    coords = torch.cat((torch.zeros(len(coords_cpu), 1, dtype=torch.int32), coords_cpu), 1).to(device)
    inputs = torch.randn(len(coords), 2, device=device) / 10
    data_identity = dict(kind='synthetic_sparse_operator_training_smoke', human_labels_used=False,
                         coordinates_sha256=_tensor_sha(coords), features_sha256=_tensor_sha(inputs),
                         shape=config['spatial_shape'], active_input_voxels=len(coords), seed=config['seed'])
    records = []
    for step in range(config['steps']):
        idle_check()
        optimizer.zero_grad(set_to_none=True)
        features = inputs.detach().clone().requires_grad_()
        torch.cuda.synchronize(device)
        started = time.perf_counter()
        with torch.autocast(device_type='cuda', dtype=torch.float16, enabled=config['amp']):
            logits, out_ids = model(features, coords)
            xyz = out_ids[:, 1:].float()
            target = torch.stack((torch.sin(xyz.sum(1) * .17), torch.cos(xyz[:, 0] * .23)), 1)
            # EVERY target is explicitly synthetic. No actual scene background.
            loss = masked_mean_loss((logits.float() - target).square(), torch.ones_like(target, dtype=torch.bool))
        if not bool(torch.isfinite(loss)):
            raise RuntimeError('nonfinite synthetic smoke loss')
        scaler.scale(loss).backward()
        scaler.unscale_(optimizer)
        gradients = {}
        for name, parameter in model.named_parameters():
            if not parameter.requires_grad:
                continue
            if parameter.grad is None or not bool(torch.isfinite(parameter.grad).all()):
                raise RuntimeError('missing/nonfinite native parameter gradient:' + name)
            norm = float(parameter.grad.norm())
            if norm <= 0:
                raise RuntimeError('zero native smoke gradient:' + name)
            gradients[name] = norm
        if features.grad is None or not bool(torch.isfinite(features.grad).all()) or float(features.grad.norm()) <= 0:
            raise RuntimeError('native sparse path did not propagate finite nonzero input gradients')
        torch.nn.utils.clip_grad_norm_([p for p in model.parameters() if p.requires_grad], config['gradient_clip'])
        previous_scale = float(scaler.get_scale())
        scaler.step(optimizer)
        scaler.update()
        if float(scaler.get_scale()) < previous_scale:
            raise RuntimeError('GradScaler skipped/overflowed smoke step; qualification failed')
        torch.cuda.synchronize(device)
        records.append(dict(step=step + 1, loss=float(loss.detach()), gradients=gradients,
                            grad_scaler_scale=float(scaler.get_scale()), step_ms=(time.perf_counter() - started) * 1000,
                            readout_dtype=str(logits.dtype), sparse_dtype='torch.float32'))
    parameters = dict(model.named_parameters())
    changes = {n: float((parameters[n] - value).detach().norm()) for n, value in before.items()}
    if not all(value > 0 for value in changes.values()):
        raise RuntimeError('optimizer did not update every selected smoke parameter')
    frozen_exact = all(torch.equal(parameters[n], value) for n, value in frozen_before.items())
    if not frozen_exact:
        raise RuntimeError('frozen smoke parameter changed')
    checkpoint = dict(schema='bevfusion-native-backward-smoke-checkpoint-v1', scope='synthetic_sparse_backward_smoke',
        model=_cpu(model.state_dict(), torch), optimizer=_cpu(optimizer.state_dict(), torch), scaler=scaler.state_dict(),
        config=copy.deepcopy(config), plan=plan, data_identity=data_identity, freeze_policy=freeze,
        runtime_identity=identity, step=config['steps'], formal_training_performed=False, deployable=False)
    path = Path(output) / 'smoke-checkpoint.pt'
    with path.open('xb') as stream:
        torch.save(checkpoint, stream)
    return dict(passed=True, synthetic_backward_performed=True, formal_training_performed=False,
                native_forward_backward_qualification=qualifications, steps=records, parameter_delta_norms=changes,
                freeze_policy=freeze, frozen_parameters_exact=frozen_exact,
                data_identity=data_identity, runtime_identity=identity,
                checkpoint=dict(path=path.name, sha256=sha_file(path), deployable=False))
