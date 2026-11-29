"""Single upstream nuScenes demo qualification; never a local fit dataset."""
import pickle
from pathlib import Path

import numpy as np

from .contract import ROOT, NATIVE_CLASSES
from .data import POINT_RANGE, verify_hashes

INFO_NAME = 'n015-2018-07-24-11-22-45+0800.pkl'
INFO_SHA = '5ced892a1c939de17b9df1c2719684f84e0103096c2f689761631d1c34fb0ac8'
POINTS_NAME = 'n015-2018-07-24-11-22-45+0800__LIDAR_TOP__1532402927647951.pcd.bin'
POINTS_SHA = '5f8f9b1b199ceff7d41cd319021a7a7b02dcd44d41f622a9e65a6a4a6be3cbdb'


def pipeline_spec():
    return [
        dict(type='LoadPointsFromFile', coord_type='LIDAR', load_dim=5, use_dim=5),
        # Native transform sets ring/time column to zero. Do not manufacture
        # nine missing sweeps by duplicating the current scan.
        dict(type='LoadPointsFromMultiSweeps', sweeps_num=0, load_dim=5, use_dim=5,
             pad_empty_sweeps=False, remove_close=False, test_mode=True),
        dict(type='LoadAnnotations3D', with_bbox_3d=True, with_label_3d=True, with_attr_label=False),
        dict(type='PointsRangeFilter', point_cloud_range=POINT_RANGE),
        dict(type='ObjectRangeFilter', point_cloud_range=POINT_RANGE),
        dict(type='ObjectNameFilter', classes=NATIVE_CLASSES),
        dict(type='Pack3DDetInputs', keys=['points', 'gt_bboxes_3d', 'gt_labels_3d'],
             meta_keys=['box_type_3d', 'box_mode_3d', 'sample_idx', 'token', 'lidar_path'])]


def inspect_official_demo(config):
    """No Torch import; verify the fixed trusted pickle BEFORE deserializing."""
    folder = ROOT / config['source_dir'] / 'demo/data/nuscenes'
    info, points = folder / INFO_NAME, folder / POINTS_NAME
    hashes = {str(info): INFO_SHA, str(points): POINTS_SHA}
    verify_hashes(hashes)
    raw = pickle.loads(info.read_bytes())
    if raw['metainfo'].get('dataset') != 'nuscenes' or len(raw['data_list']) != 1:
        raise ValueError('fixed official single-frame nuScenes demo required')
    record = raw['data_list'][0]
    if (record['lidar_points']['lidar_path'] != POINTS_NAME or record['lidar_points']['num_pts_feats'] != 5
            or len(record['instances']) != 69 or record.get('lidar_sweeps')):
        raise ValueError('official annotation/point pairing or single scan identity changed')
    categories = raw['metainfo']['categories']
    if set(categories) != set(NATIVE_CLASSES) or sorted(categories.values()) != list(range(10)):
        raise ValueError('official category names/indices mismatch')
    cloud = np.fromfile(points, np.float32).reshape(-1, 5)
    if not np.isfinite(cloud).all():
        raise ValueError('official demo points are nonfinite')
    invalid_velocity = sum('velocity' not in obj or np.asarray(obj['velocity']).shape != (2,)
        or not np.isfinite(obj['velocity']).all() for obj in record['instances'])
    return dict(kind='official_nuscenes_demo_loss_smoke', pkl_path=str(info), points_path=str(points),
        source_hashes=hashes, raw_instance_count=len(record['instances']), raw_point_count=len(cloud),
        token=record['token'], sample_idx=record['sample_idx'], categories=categories,
        model_classes=NATIVE_CLASSES,
        expected_label_mapping={str(categories[name]): NATIVE_CLASSES.index(name) for name in categories},
        velocity_supervised=False, raw_missing_or_nonfinite_velocity_count=invalid_velocity,
        pipeline=pipeline_spec(), annotation_mode='NuScenesDataset frame_based with_velocity=False use_valid_flag=True (official train cfg)',
        augmentation_policy='single key scan; no DB sampling, random augmentation, shuffle or padded duplicate sweeps',
        conversion_rules=dict(labels='native NuScenesDataset class-name mapping to model class order; -1 filtered natively',
            boxes='native parse_ann_info LiDARInstance3DBoxes gravity origin (0.5,0.5,0.5) to bottom; native ObjectRangeFilter yaw normalization',
            objects='native bbox_3d_isvalid mask (official train cfg), ObjectRangeFilter BEV range, ObjectNameFilter',
            points='native LoadPointsFromFile + zero-sweep MultiSweeps (time lag zero) + PointsRangeFilter',
            velocity='all velocity loss weights zero and branch frozen; no inferred stationary targets'),
        local_adaptation_performed=False, local_labels_created=False, independent_qa=False,
        formal_fit_dataset=False, synthetic=False, accepted=False, deployable=False)


def load_official_demo(config, torch):
    """Use actual native dataset parsing/transforms, with no guessed box origin."""
    from mmdet3d.datasets import NuScenesDataset
    from .native import _tensor_sha
    identity = inspect_official_demo(config)
    source_classes = list(NuScenesDataset.METAINFO['classes'])
    categories = identity['categories']
    if {name: i for i, name in enumerate(source_classes)} != categories:
        raise ValueError('native dataset METAINFO disagrees with demo class names')
    dataset = NuScenesDataset(data_root=str(Path(identity['pkl_path']).parent), ann_file=identity['pkl_path'],
        data_prefix=dict(pts=str(Path(identity['points_path']).parent)),
        metainfo=dict(classes=NATIVE_CLASSES), pipeline=pipeline_spec(), box_type_3d='LiDAR',
        modality=dict(use_lidar=True, use_camera=False), load_type='frame_based',
        with_velocity=False, use_valid_flag=True, test_mode=False, filter_empty_gt=False,
        serialize_data=False, show_ins_var=False)
    if len(dataset) != 1:
        raise ValueError('official smoke must not select another frame')
    mapping = {str(k): int(v) for k, v in dataset.label_mapping.items() if k != -1}
    if mapping != identity['expected_label_mapping']:
        raise ValueError('native name-based label mapping mismatch')
    parsed_count = len(dataset.get_data_info(0)['ann_info']['gt_labels_3d'])
    packed = dataset.prepare_data(0)  # No __getitem__ retry/resampling.
    if packed is None:
        raise ValueError('native official demo pipeline returned no data')
    points, sample = packed['inputs']['points'], packed['data_samples']
    boxes, labels = sample.gt_instances_3d.bboxes_3d, sample.gt_instances_3d.labels_3d
    if (points.ndim != 2 or points.shape[1] != 5 or boxes.tensor.shape[1] != 7 or len(boxes) == 0
            or not bool(torch.isfinite(points).all()) or not bool(torch.isfinite(boxes.tensor).all())
            or not bool((boxes.tensor[:, 3:6] > 0).all())
            or not bool(((labels >= 0) & (labels < 10)).all())
            or not bool((points[:, 4] == 0).all())):
        raise ValueError('invalid native demo dataset tensors')
    identity.update(native_label_mapping=mapping, native_dataset_class=type(dataset).__module__ + '.' + type(dataset).__name__,
        parsed_valid_instance_count=parsed_count, retained_instance_count=len(boxes),
        retained_point_count=len(points), point_tensor_sha256=_tensor_sha(points),
        bottom_box_tensor_sha256=_tensor_sha(boxes.tensor), label_tensor_sha256=_tensor_sha(labels),
        bottom_boxes=boxes.tensor.tolist(), model_labels=labels.tolist(),
        retained_class_counts={name: int((labels == i).sum()) for i, name in enumerate(NATIVE_CLASSES)})
    verify_hashes(identity['source_hashes'])
    return points, sample, identity


def pad_unsupervised_velocity(sample, torch):
    """Native parser has already converted origin; preserve its 7D values exactly."""
    native_boxes = sample.gt_instances_3d.bboxes_3d
    physical = native_boxes.tensor
    if physical.ndim != 2 or physical.shape[1] != 7:
        raise ValueError('native parsed seven-dimensional boxes required')
    # Native box class constructor defaults to its canonical bottom origin,
    # just like its own .to()/.clone(). No raw-pickle origin interpretation.
    padded = type(native_boxes)(torch.cat((physical, physical.new_zeros((len(physical), 2))), 1),
                                box_dim=9, with_yaw=native_boxes.with_yaw)
    if not torch.equal(padded.tensor[:, :7], physical):
        raise RuntimeError('velocity padding changed native parsed physical box values')
    sample.gt_instances_3d.bboxes_3d = padded
