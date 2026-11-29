"""Reversible, explicit precision experiments; not imported by default runtime.

Sparse voxelization/convolution, BEV geometry and decoding remain FP32. Lower
precision is restricted to named dense feature modules and their outputs are
converted back to FP32 before other parts of the pinned network execute.
"""
from contextlib import contextmanager
import functools

VARIANTS = ('fp32', 'tf32', 'dense-fp16', 'dense-bf16', 'fuse-fp32', 'fuse-tf32', 'fuse-dense-fp16',
            'fast-voxel-fp32', 'fast-voxel-tf32', 'fast-voxel-dense-fp16')
DENSE_MODULES = ('pts_backbone', 'pts_neck', 'img_backbone', 'img_neck', 'fusion_layer')


def _float_output(value, torch):
    if isinstance(value, torch.Tensor):
        return value.float() if value.is_floating_point() else value
    if isinstance(value, tuple):
        return tuple(_float_output(v, torch) for v in value)
    if isinstance(value, list):
        return [_float_output(v, torch) for v in value]
    if isinstance(value, dict):
        return {k: _float_output(v, torch) for k, v in value.items()}
    return value


def fuse_dense_batchnorm(model, torch):
    """Fuse only adjacent eval Conv2d+BatchNorm2d; never sparse convolutions."""
    fused = []
    def visit(module, prefix=''):
        children = list(module.named_children())
        for (first, conv), (second, bn) in zip(children, children[1:]):
            if (isinstance(module, torch.nn.Sequential)
                    and isinstance(conv, torch.nn.Conv2d) and isinstance(bn, torch.nn.BatchNorm2d)):
                setattr(module, first, torch.nn.utils.fuse_conv_bn_eval(conv, bn))
                setattr(module, second, torch.nn.Identity())
                fused.append(prefix + first + '+' + second)
        # MMCV ConvModule is not Sequential; its declared order is authoritative.
        if (getattr(module, 'order', None) == ('conv', 'norm', 'act')
                and isinstance(getattr(module, 'conv', None), torch.nn.Conv2d)
                and isinstance(getattr(module, 'norm', None), torch.nn.BatchNorm2d)):
            module.conv = torch.nn.utils.fuse_conv_bn_eval(module.conv, module.norm)
            setattr(module, module.norm_name, torch.nn.Identity())
            fused.append(prefix + 'conv+' + module.norm_name)
        for name, child in module.named_children():
            visit(child, prefix + name + '.')
    if model.training:
        raise ValueError('batchnorm folding requires eval model')
    visit(model)
    return fused


class PrecisionExperiment:
    """One experiment per isolated backend. Fusion is in-memory candidate only."""
    def __init__(self, backend, variant='fp32'):
        if variant not in VARIANTS:
            raise ValueError('unknown precision experiment')
        self.backend, self.variant, self.originals = backend, variant, []
        self.original_voxelizer = None
        if variant.startswith('fast-voxel-'):
            from .fast_voxel import build_fast_voxelizer
            self.original_voxelizer = backend.model.pts_voxel_layer
            backend.model.pts_voxel_layer = build_fast_voxelizer(self.original_voxelizer, backend.torch)
        self.fused = fuse_dense_batchnorm(backend.model, backend.torch) if variant.startswith('fuse-') else []
        self.dtype = (backend.torch.float16 if 'fp16' in variant else
                      backend.torch.bfloat16 if 'bf16' in variant else None)
        if self.dtype is not None:
            torch = backend.torch
            for name in DENSE_MODULES:
                module = getattr(backend.model, name, None)
                if module is None:
                    continue
                original = module.forward
                @functools.wraps(original)
                def forward(*args, _original=original, **kwargs):
                    with torch.autocast('cuda', dtype=self.dtype):
                        result = _original(*args, **kwargs)
                    return _float_output(result, torch)
                self.originals.append((module, original))
                module.forward = forward

    @contextmanager
    def context(self):
        torch = self.backend.torch
        old = (torch.backends.cuda.matmul.allow_tf32, torch.backends.cudnn.allow_tf32)
        enable = self.variant.endswith('tf32')
        torch.backends.cuda.matmul.allow_tf32 = enable
        torch.backends.cudnn.allow_tf32 = enable
        try:
            yield
        finally:
            torch.backends.cuda.matmul.allow_tf32, torch.backends.cudnn.allow_tf32 = old

    def close(self):
        for module, original in self.originals:
            module.forward = original
        self.originals = []
        if self.original_voxelizer is not None:
            self.backend.model.pts_voxel_layer = self.original_voxelizer
            self.original_voxelizer = None


class StageProfiler:
    """CUDA-event GPU time plus CPU wall spans, only during an offline profile."""
    MODULES = ('pts_voxel_layer', 'pts_middle_encoder', 'pts_backbone', 'pts_neck',
               'img_backbone', 'img_neck', 'view_transform', 'fusion_layer', 'bbox_head')

    def __init__(self, backend):
        self.backend, self.handles, self.events = backend, [], {}
        self.voxel_shapes = []
        torch = backend.torch
        for name in self.MODULES:
            module = getattr(backend.model, name, None)
            if module is None:
                continue
            def before(module, args, name=name):
                start = torch.cuda.Event(enable_timing=True)
                end = torch.cuda.Event(enable_timing=True)
                start.record(); self.events.setdefault(name, []).append((start, end))
            def after(module, args, value, name=name):
                self.events[name][-1][1].record()
                if name == 'pts_voxel_layer' and isinstance(value, tuple):
                    self.voxel_shapes.append([list(v.shape) for v in value])
            self.handles += [module.register_forward_pre_hook(before), module.register_forward_hook(after)]

    def reset(self):
        self.events, self.voxel_shapes = {}, []

    def report(self):
        self.backend.torch.cuda.synchronize()
        return dict(gpu_stage_ms={name: sum(a.elapsed_time(b) for a, b in values)
                                  for name, values in self.events.items()}, voxel_shapes=self.voxel_shapes)

    def close(self):
        for handle in self.handles:
            handle.remove()
        self.handles = []
