"""Native DatasetTemplate, strict checkpoint loading, FP32 forward and NMS."""
import hashlib
import json
from pathlib import Path
import sys
import time

import numpy as np

WEIGHT_SHA = '91ed447620a0e83da9a788f844255506f8ce193a02fdccdc2e5adabd7aa4e3d2'
CONFIG_SHA = '162af5d301978c35d2b75a56ad95ff13def4aadc998cf9d2494c40edef078ba4'


def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


class Engine:
    def __init__(self, source, config, checkpoint, *, precision='fp32'):
        import torch
        import yaml
        from easydict import EasyDict
        if sha256(config) != CONFIG_SHA or sha256(checkpoint) != WEIGHT_SHA:
            raise ValueError('Weight or complete training YAML identity mismatch')
        source = Path(source).resolve()
        manifest_path = source.parent / 'adaptations.json'
        manifest = json.loads(manifest_path.read_text())
        edits = {r['path']: r['after'] for r in manifest['changes']}
        for relative, original_hash in manifest['original_files'].items():
            if sha256(source / relative) != edits.get(relative, original_hash):
                raise ValueError(f'Runtime source identity mismatch: {relative}')
        sys.path.insert(0, str(source))
        from pcdet.datasets import DatasetTemplate
        from pcdet.models import build_network, load_data_to_gpu
        self.load_data_to_gpu = load_data_to_gpu
        cfg = EasyDict(yaml.safe_load(Path(config).read_text()))
        if list(cfg.CLASS_NAMES) != ['Vehicle', 'Pedestrian', 'Cyclist']:
            raise ValueError('Class order mismatch')
        if list(cfg.DATA_CONFIG.POINT_FEATURE_ENCODING.used_feature_list) != ['x', 'y', 'z']:
            raise ValueError('Only XYZ is supported')
        if precision not in ('fp32', 'tf32', 'fp16'):
            raise ValueError('Expected precision fp32, tf32 or fp16')
        self.precision = precision
        torch.backends.cuda.matmul.allow_tf32 = precision == 'tf32'
        torch.backends.cudnn.allow_tf32 = precision == 'tf32'
        torch.backends.cudnn.benchmark = precision != 'fp32'
        self.dataset = DatasetTemplate(cfg.DATA_CONFIG, cfg.CLASS_NAMES, training=False)
        self.model = build_network(cfg.MODEL, len(cfg.CLASS_NAMES), self.dataset)
        allowed = [(np._core.multiarray.scalar, 'numpy.core.multiarray.scalar'), np.dtype,
                   type(np.dtype('float64')), type(np.dtype('float32')), type(np.dtype('int64'))]
        with torch.serialization.safe_globals(allowed):
            state = torch.load(checkpoint, map_location='cpu', weights_only=True)
        model_state = self.model.state_dict()
        weights = state['model_state']
        missing = sorted(set(model_state) - set(weights))
        extra = sorted(set(weights) - set(model_state))
        shapes = {k: [list(model_state[k].shape), list(weights[k].shape)]
                  for k in set(weights) & set(model_state)
                  if model_state[k].shape != weights[k].shape}
        if missing or extra or shapes:
            raise RuntimeError(json.dumps(dict(missing=missing, extra=extra, shapes=shapes)))
        self.model.load_state_dict(weights, strict=True)
        self.model.float().cuda().eval()
        self.post_ms = 0.
        original_post = self.model.post_processing

        def measured_post(batch):
            torch.cuda.synchronize()
            start = time.perf_counter()
            # Preserve native decoding/NMS in FP32 even when convolutions use AMP.
            if precision == 'fp16':
                for key in ('batch_box_preds', 'batch_cls_preds'):
                    if key in batch:
                        batch[key] = batch[key].float()
            with torch.autocast('cuda', enabled=False):
                result = original_post(batch)
            torch.cuda.synchronize()
            self.post_ms = (time.perf_counter() - start) * 1000
            return result

        self.model.post_processing = measured_post
        self.identity = dict(checkpoint_sha256=WEIGHT_SHA, config_sha256=CONFIG_SHA,
            epoch=state['epoch'], iteration=int(state['it']), state_entries=len(weights),
            strict_load=True, precision={'fp32':'FP32', 'tf32':'TF32',
                'fp16':'FP16 autocast / FP32 postprocess'}[precision],
            tf32=precision == 'tf32', cudnn_benchmark=precision != 'fp32', source=str(source),
            torch=torch.__version__, cuda_runtime=torch.version.cuda,
            source_adaptations_sha256=sha256(manifest_path),
            gpu=torch.cuda.get_device_name(0), classes=cfg.CLASS_NAMES,
            grid_size=self.dataset.grid_size.tolist(), score_threshold=.1, nms_threshold=.7)

    def predict(self, points, frame_id):
        import torch
        started = time.perf_counter()
        points = np.asarray(points)
        if points.ndim != 2 or points.shape[1] != 3 or points.dtype != np.float32:
            raise ValueError('Expected float32 Nx3 model-frame input')
        if not len(points):
            return dict(pred_boxes=np.empty((0, 7), np.float32),
                        pred_scores=np.empty(0, np.float32), pred_labels=np.empty(0, np.int64)), dict(
                        empty_reason='no_points_after_preprocessing', voxel_count=0,
                        prepare_ms=0., h2d_ms=0., forward_ms=0., post_ms=0., total_ms=0.)
        data = self.dataset.prepare_data(dict(points=points.copy(), frame_id=frame_id))
        voxel_count = len(data['voxels'])
        info = dict(voxel_count=voxel_count,
                    retained_voxel_points=int(data['voxel_num_points'].sum()),
                    max_points_in_retained_voxel=int(data['voxel_num_points'].max(initial=0)),
                    voxels_at_32_point_cap=int((data['voxel_num_points'] == 32).sum()),
                    at_voxel_capacity=voxel_count == 60000)
        if not voxel_count:
            result, timing = self.predict(np.empty((0, 3), np.float32), frame_id)
            timing['empty_reason'] = 'native_voxelizer_returned_no_voxels'
            return result, timing
        batch = self.dataset.collate_batch([data])
        torch.cuda.synchronize()
        prepared = time.perf_counter()
        self.load_data_to_gpu(batch)
        torch.cuda.synchronize()
        copied = time.perf_counter()
        with torch.inference_mode(), torch.autocast('cuda', dtype=torch.float16,
                                                   enabled=self.precision == 'fp16'):
            predictions, _ = self.model(batch)
        torch.cuda.synchronize()
        ended = time.perf_counter()
        result = {k: predictions[0][k].detach().cpu().numpy()
                  for k in ('pred_boxes', 'pred_scores', 'pred_labels')}
        if any(not np.isfinite(a).all() for a in result.values()):
            raise RuntimeError('Non-finite native model predictions')
        if not np.isin(result['pred_labels'], [1, 2, 3]).all():
            raise RuntimeError('Unexpected class IDs')
        info.update(prepare_ms=(prepared-started)*1000, h2d_ms=(copied-prepared)*1000,
                    forward_ms=(ended-copied)*1000-self.post_ms, post_ms=self.post_ms,
                    total_ms=(ended-started)*1000)
        return result, info
