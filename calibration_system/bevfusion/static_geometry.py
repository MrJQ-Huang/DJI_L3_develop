"""Inference-only, single-entry geometry/index cache for official BEVFusion.

Instance methods are temporarily bound; official source/parameters stay intact.
Dynamic features are never cached. Pooling calls the SAME extension object
resolved from the original bev_pool function, with its original sort order,
int32 coordinates/intervals, output permutation, and Z concatenation.
"""
import threading
from types import MethodType


class StaticGeometryCache:
    MAX_CACHE_BYTES = 256 * 1024**2

    def __init__(self, view_transform, torch):
        self.torch, self.view_transform = torch, view_transform
        self.lock = threading.RLock()
        self.closed = False
        self.stats = dict(geometry_hits=0, geometry_rebuilds=0, pool_hits=0, pool_rebuilds=0,
                          empty_pool_rejections=0, budget_fallbacks=0)
        self._geometry_inputs = self._geometry_state = None
        self._geometry_value = self._geometry_guard = None
        self._pool = None
        self._saved = {}
        for name in ('get_geometry', 'bev_pool'):
            original = getattr(view_transform, name)
            if getattr(getattr(original, '__func__', None), '_static_geometry_cache', False):
                raise ValueError('view_transform already has a StaticGeometryCache')
            self._saved[name] = (name in vars(view_transform), vars(view_transform).get(name), original)
        self._original_geometry = self._saved['get_geometry'][2]
        self._original_pool = self._saved['bev_pool'][2]
        function = getattr(self._original_pool, '__func__', self._original_pool)
        native_pool = function.__globals__.get('bev_pool')
        self._extension = getattr(native_pool, '__globals__', {}).get('bev_pool_ext')
        if not callable(getattr(self._extension, 'bev_pool_forward', None)):
            raise ValueError('cannot resolve the original official bev_pool_ext.bev_pool_forward')
        for name in ('frustum', 'dx', 'bx', 'nx'):
            if not isinstance(getattr(view_transform, name, None), torch.Tensor):
                raise ValueError('view_transform missing tensor state: ' + name)
        owner = self

        def get_geometry(_view, camera2lidar_rots, camera2lidar_trans, intrins, post_rots, post_trans, **kwargs):
            return owner._get_geometry(camera2lidar_rots, camera2lidar_trans, intrins, post_rots, post_trans, **kwargs)

        def bev_pool(_view, geom_feats, x):
            return owner._bev_pool(geom_feats, x)

        get_geometry._static_geometry_cache = bev_pool._static_geometry_cache = True
        view_transform.get_geometry = MethodType(get_geometry, view_transform)
        view_transform.bev_pool = MethodType(bev_pool, view_transform)

    def _require_inference(self, *tensors):
        if self.closed:
            raise RuntimeError('StaticGeometryCache is closed')
        if self.torch.is_grad_enabled() or getattr(self.view_transform, 'training', False):
            raise RuntimeError('StaticGeometryCache requires no_grad/inference_mode and eval')
        if any(t.requires_grad for t in tensors if isinstance(t, self.torch.Tensor)):
            raise RuntimeError('StaticGeometryCache does not accept gradient-carrying inputs')

    def _snapshot(self, value):
        if isinstance(value, self.torch.Tensor):
            return value.detach().clone()
        if isinstance(value, tuple):
            return tuple(self._snapshot(v) for v in value)
        if isinstance(value, list):
            return [self._snapshot(v) for v in value]
        if isinstance(value, dict):
            return {k: self._snapshot(v) for k, v in value.items()}
        return value

    def _equal(self, a, b):
        if isinstance(a, self.torch.Tensor) or isinstance(b, self.torch.Tensor):
            return (isinstance(a, self.torch.Tensor) and isinstance(b, self.torch.Tensor)
                    and a.shape == b.shape and a.dtype == b.dtype and a.device == b.device
                    and a.layout == b.layout and self.torch.equal(a, b))
        if type(a) is type(b) and isinstance(a, (tuple, list)):
            return len(a) == len(b) and all(self._equal(x, y) for x, y in zip(a, b))
        if isinstance(a, dict) and isinstance(b, dict):
            return a.keys() == b.keys() and all(self._equal(a[k], b[k]) for k in a)
        return type(a) is type(b) and a == b

    def _bytes(self, value):
        if isinstance(value, self.torch.Tensor):
            return value.numel() * value.element_size()
        if isinstance(value, (tuple, list)):
            return sum(self._bytes(v) for v in value)
        if isinstance(value, dict):
            return sum(self._bytes(v) for v in value.values())
        return 0

    @property
    def cache_bytes(self):
        return self._bytes((self._geometry_inputs, self._geometry_state, self._geometry_value,
                            self._geometry_guard, self._pool))

    def _state(self):
        view = self.view_transform
        return dict(tensors=tuple(getattr(view, name) for name in ('frustum', 'dx', 'bx', 'nx')),
                    attributes=tuple((name, getattr(view, name, None)) for name in
                                     ('image_size', 'feature_size', 'xbound', 'ybound', 'zbound', 'dbound', 'D', 'C')))

    def clear(self):
        with self.lock:
            self._geometry_inputs = self._geometry_state = None
            self._geometry_value = self._geometry_guard = self._pool = None

    def _get_geometry(self, camera2lidar_rots, camera2lidar_trans, intrins, post_rots, post_trans, **kwargs):
        with self.lock:
            inputs = (camera2lidar_rots, camera2lidar_trans, intrins, post_rots, post_trans, kwargs)
            self._require_inference(*inputs[:5], *kwargs.values())
            if set(kwargs) - {'extra_rots', 'extra_trans'}:
                raise ValueError('unsupported get_geometry keyword; refusing an incomplete static key')
            state = self._state()
            if (self._equal(self._geometry_inputs, inputs) and self._equal(self._geometry_state, state)
                    and self._equal(self._geometry_value, self._geometry_guard)
                    and self._geometry_value is not None):
                self.stats['geometry_hits'] += 1
                return self._geometry_value
            self.clear()  # New camera/grid invalidates BOTH geometry and pool indexing.
            value = self._original_geometry(*inputs[:5], **kwargs)
            if not isinstance(value, self.torch.Tensor) or value.ndim != 6 or value.shape[-1] != 3:
                raise ValueError('official geometry must have B,N,D,H,W,3 layout')
            self.stats['geometry_rebuilds'] += 1
            # Include a geometry guard and a future pool snapshot in the budget.
            if self._bytes(inputs) + self._bytes(state) + 3 * self._bytes(value) > self.MAX_CACHE_BYTES:
                self.stats['budget_fallbacks'] += 1
                return value
            self._geometry_inputs, self._geometry_state = self._snapshot(inputs), self._snapshot(state)
            self._geometry_value, self._geometry_guard = value, self._snapshot(value)
            return value

    def _build_pool(self, geom, x):
        torch, view = self.torch, self.view_transform
        B, N, D, H, W, C = x.shape
        count = B * N * D * H * W
        # Same truncation toward zero and same original XYZ bounds, not floor().
        coords = ((geom - (view.bx - view.dx / 2.0)) / view.dx).long().view(count, 3)
        batch = torch.cat([torch.full([count // B, 1], i, device=x.device, dtype=torch.long) for i in range(B)])
        coords = torch.cat((coords, batch), 1)
        kept = ((coords[:, 0] >= 0) & (coords[:, 0] < view.nx[0])
                & (coords[:, 1] >= 0) & (coords[:, 1] < view.nx[1])
                & (coords[:, 2] >= 0) & (coords[:, 2] < view.nx[2]))
        coords = coords[kept]
        if not len(coords):
            self._pool = None
            self.stats['empty_pool_rejections'] += 1
            raise ValueError('no valid BEV pool points; no fabricated interval or zero-point fallback')
        Z, X, Y = (int(view.nx[i]) for i in (2, 0, 1))
        ranks = coords[:, 0] * (Y * Z * B) + coords[:, 1] * (Z * B) + coords[:, 2] * B + coords[:, 3]
        order = ranks.argsort()  # EXACT official argsort; do not request stable=True.
        coords, ranks = coords[order], ranks[order]
        starts_mask = torch.ones(len(ranks), device=x.device, dtype=torch.bool)
        starts_mask[1:] = ranks[1:] != ranks[:-1]
        starts = torch.where(starts_mask)[0].int()
        lengths = torch.zeros_like(starts)
        lengths[:-1] = starts[1:] - starts[:-1]
        lengths[-1] = len(ranks) - starts[-1]
        gather = torch.arange(count, device=x.device, dtype=torch.long)[kept][order]
        return dict(geometry=self._snapshot(geom), grid=self._snapshot((view.dx, view.bx, view.nx)),
                    shape=tuple(x.shape), feature_dtype=x.dtype, feature_device=x.device,
                    kept=kept, sort_indices=order, ranks=ranks, coords=coords.int(), gather_indices=gather,
                    interval_starts=starts, interval_lengths=lengths, output_dimensions=(B, Z, X, Y))

    def _bev_pool(self, geom_feats, x):
        with self.lock:
            self._require_inference(geom_feats, x)
            torch, view = self.torch, self.view_transform
            if (not isinstance(x, torch.Tensor) or x.ndim != 6 or x.dtype != torch.float32
                    or not isinstance(geom_feats, torch.Tensor) or tuple(geom_feats.shape) != (*x.shape[:5], 3)
                    or geom_feats.device != x.device or any(v <= 0 for v in x.shape)):
                raise ValueError('pool requires nonempty FP32 B,N,D,H,W,C and matching geometry on one device')
            if view.nx.shape != (3,) or bool((view.nx <= 0).any()):
                raise ValueError('positive XYZ pooling grid required')
            pool = self._pool
            hit = (pool is not None and pool['shape'] == tuple(x.shape) and pool['feature_dtype'] == x.dtype
                   and pool['feature_device'] == x.device and self._equal(pool['geometry'], geom_feats)
                   and self._equal(pool['grid'], (view.dx, view.bx, view.nx)))
            if hit:
                self.stats['pool_hits'] += 1
            else:
                self._pool = None
                # Bound temporary geometry/index allocations before materializing them.
                count = x.numel() // x.shape[-1]
                if self.cache_bytes + self._bytes(geom_feats) + count * 100 > self.MAX_CACHE_BYTES:
                    self.stats['budget_fallbacks'] += 1
                    return self._original_pool(geom_feats, x)
                pool = self._build_pool(geom_feats, x)
                self.stats['pool_rebuilds'] += 1
                if self.cache_bytes + self._bytes(pool) <= self.MAX_CACHE_BYTES:
                    self._pool = pool
                else:
                    self.stats['budget_fallbacks'] += 1
            # No feature reuse: same rows/order as x.reshape(...)[kept][argsort].
            features = x.reshape(-1, x.shape[-1])[pool['gather_indices']].contiguous()
            out = self._extension.bev_pool_forward(features, pool['coords'], pool['interval_lengths'],
                                                   pool['interval_starts'], *pool['output_dimensions'])
            out = out.permute(0, 4, 1, 2, 3).contiguous()
            return torch.cat(out.unbind(dim=2), 1)

    def close(self):
        with self.lock:
            if self.closed:
                return
            for name, (was_instance_attribute, previous, _) in self._saved.items():
                if was_instance_attribute:
                    setattr(self.view_transform, name, previous)
                else:
                    vars(self.view_transform).pop(name, None)
            self.clear()
            self.closed = True
            self.view_transform = self._original_geometry = self._original_pool = self._extension = None
            self._saved.clear()
