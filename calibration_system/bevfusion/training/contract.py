"""CPU gates: partial reviewed positives are NOT full native training targets."""
import copy
import fnmatch
import hashlib
import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
NATIVE_CLASSES = ['car', 'truck', 'construction_vehicle', 'bus', 'trailer', 'barrier',
                  'motorcycle', 'bicycle', 'pedestrian', 'traffic_cone']


def sha_file(path):
    digest = hashlib.sha256()
    with Path(path).open('rb') as stream:
        for chunk in iter(lambda: stream.read(1024**2), b''):
            digest.update(chunk)
    return digest.hexdigest()


def load_config(path):
    value = json.loads(Path(path).read_text())
    fields = {'schema', 'seed', 'steps', 'learning_rate', 'amp', 'amp_dtype', 'initial_scale',
              'gradient_clip', 'trainable_patterns', 'device', 'spatial_shape', 'minimum_train_frames',
              'minimum_validation_frames', 'source_commit', 'runtime_image'}
    full = isinstance(value, dict) and value.get('schema') == 'bevfusion-native-full-head-config-v1'
    if full:
        fields |= {'source_dir', 'model_manifest', 'weight_decay', 'checkpoint_interval'}
    if (not isinstance(value, dict) or set(value) != fields
            or value['schema'] not in ('bevfusion-native-training-config-v1', 'bevfusion-native-full-head-config-v1')):
        raise ValueError('native training config schema/fields mismatch')
    for key, low, high in (('seed', 0, 2**31 - 1), ('steps', 1, 10000 if full else 20), ('minimum_train_frames', 8, 10000),
                           ('minimum_validation_frames', 4, 10000)):
        if type(value[key]) is not int or not low <= value[key] <= high:
            raise ValueError('invalid bounded training config:' + key)
    for key in ('learning_rate', 'initial_scale', 'gradient_clip'):
        v = value[key]
        if type(v) not in (float, int) or not math.isfinite(v) or v <= 0:
            raise ValueError('invalid positive training config:' + key)
    if (type(value['amp']) is not bool or value['amp_dtype'] != 'float16'
            or not isinstance(value['device'], str) or not value['device'].startswith('cuda:')
            or not isinstance(value['spatial_shape'], list) or len(value['spatial_shape']) != 3
            or any(type(v) is not int or not 5 <= v <= 32 for v in value['spatial_shape'])
            or value['runtime_image'] != 'agps-bevfusion:runtime-20261110'
            or value['source_commit'] != 'fe25f7a51d36e3702f961e198894580d83c4387b'
            or not isinstance(value['trainable_patterns'], list) or not value['trainable_patterns']
            or any(not isinstance(p, str) or not p for p in value['trainable_patterns'])):
        raise ValueError('unsupported native precision/environment/freeze config')
    if full:
        if (value['trainable_patterns'] != ['bbox_head.*'] or type(value['weight_decay']) not in (int, float)
                or not math.isfinite(value['weight_decay']) or value['weight_decay'] < 0
                or type(value['checkpoint_interval']) is not int or not 1 <= value['checkpoint_interval'] <= 10000
                or value['source_dir'] != 'data/bevfusion/workspaces/mmdetection3d'
                or value['model_manifest'] != 'data/bevfusion/artifacts/model-manifest.json'):
            raise ValueError('full native fit requires fixed isolated source and head-only policy')
    return value


def apply_freeze_policy(model, patterns):
    """Explicit names/globs; no implicit unfreezing or final-row adaptation."""
    names = dict(model.named_parameters())
    for pattern in patterns:
        if not any(fnmatch.fnmatchcase(name, pattern) for name in names):
            raise ValueError('freeze policy pattern matches no parameter: ' + pattern)
    trainable, frozen = [], []
    for name, parameter in names.items():
        selected = any(fnmatch.fnmatchcase(name, p) for p in patterns)
        parameter.requires_grad_(selected)
        (trainable if selected else frozen).append(name)
    if not trainable:
        raise ValueError('freeze policy leaves no trainable parameter')
    return dict(trainable=trainable, frozen=frozen)


def _reference(base, ref):
    if not isinstance(ref, dict) or set(ref) != {'path', 'sha256'}:
        raise ValueError('training data reference requires path/sha256')
    relative = Path(ref['path'])
    if relative.is_absolute() or '..' in relative.parts:
        raise ValueError('training data reference must remain within manifest directory')
    path = base / relative
    if path.is_symlink() or not path.resolve(strict=True).is_relative_to(base):
        raise ValueError('training data reference escapes manifest directory')
    if sha_file(path) != ref['sha256']:
        raise ValueError('training data reference hash changed')
    return path.resolve()


def inspect_complete_manifest(path, config):
    """Legacy v1 declaration only; the v2 full-frame loader is separate.

    A declared point ROI alone cannot make default official query/anchor losses
    safe. complete_roi requires an explicit outside-all-losses ignore policy;
    implementation of that policy remains UNSUPPORTED, regardless of receipts.
    """
    path = Path(path).resolve(strict=True)
    raw = json.loads(path.read_text())
    if (raw.get('schema') != 'bevfusion-native-complete-data-v1' or raw.get('version') != 1
            or raw.get('classes') != NATIVE_CLASSES or raw.get('units') != 'meters,radians'
            or raw.get('box_format') != 'x,y,z_bottom,dx,dy,dz,yaw'
            or raw.get('supervision') not in ('full_scene', 'complete_roi')
            or raw.get('exhaustive_within_scope') is not True or not isinstance(raw.get('frames'), list)):
        raise ValueError('explicit complete native-class annotation/ROI manifest required')
    if raw['supervision'] == 'complete_roi' and raw.get('outside_roi_policy') != 'ignore_all_queries_and_losses':
        raise ValueError('complete ROI requires explicit ignore for ALL outside queries and losses')
    identities = {role: set() for role in ('training', 'historical_validation_seen')}
    counts = {role: 0 for role in identities}
    hashes = {str(path): sha_file(path)}
    for frame in raw['frames']:
        role = frame.get('role')
        if role not in identities or not frame.get('scene') or not frame.get('frame_id'):
            raise ValueError('complete training data requires explicit scene/frame/allowed role')
        refs = {}
        for key in ('points', 'labels', 'geometry_profile', 'review'):
            target = _reference(path.parent, frame[key])
            hashes[str(target)] = frame[key]['sha256']
            refs[key] = target
        if raw['supervision'] == 'complete_roi':
            target = _reference(path.parent, frame['roi_mask'])
            hashes[str(target)] = frame['roi_mask']['sha256']
        review = json.loads(refs['review'].read_text())
        if (review.get('schema') != 'agps-bevfusion-complete-3d-review-v1'
                or review.get('action') != 'explicit_complete_3d_review'
                or review.get('human_verified') is not True or review.get('exhaustive_within_scope') is not True
                or review.get('supervision') != raw['supervision']
                or review.get('frame_id') != frame['frame_id'] or review.get('scene') != frame['scene']
                or not isinstance(review.get('reviewer'), str) or not review['reviewer'].strip()
                or any(review.get(key + '_sha256') != frame[key]['sha256'] for key in ('points', 'labels', 'geometry_profile'))
                or (raw['supervision'] == 'full_scene' and review.get('full_scene_3d_verified') is not True)
                or (raw['supervision'] == 'complete_roi' and review.get('roi_mask_sha256') != frame['roi_mask']['sha256'])):
            raise ValueError('complete annotation human receipt/source binding missing')
        identity = frame['points']['sha256']
        if identity in identities[role]:
            raise ValueError('duplicate complete-data input cannot inflate counts')
        identities[role].add(identity)
        counts[role] += 1
    if identities['training'] & identities['historical_validation_seen']:
        raise ValueError('complete-data split leakage')
    return dict(kind='declared_complete_native_data', supervision=raw['supervision'], counts=counts,
                minimum_counts_met=counts['training'] >= config['minimum_train_frames']
                and counts['historical_validation_seen'] >= config['minimum_validation_frames'],
                loader_implemented=False, declaration_only=True, source_hashes=hashes)


def build_plan(config, *, session=None, data_manifest=None):
    """No torch/MMCV import, GPU inspection, label creation or source writes."""
    if session is not None and data_manifest is not None:
        raise ValueError('choose session OR complete data manifest')
    full = config['schema'] == 'bevfusion-native-full-head-config-v1'
    reasons = [] if full else ['full native fit requires native-full-head.json; smoke config cannot train the detector']
    if session is not None:
        from calibration_system.bevfusion.adaptation.person_data import prepare_dataset
        dataset = prepare_dataset(session)
        identity = dict(kind='partial_person_positive', session=str(Path(session).resolve()),
                        counts=dataset['counts'], diagnostic_ready=dataset['diagnostic_ready'],
                        pilot_minimum_ready=dataset['ready_for_fit'], scope=dataset['scope'],
                        source_hashes=dataset['source_hashes'])
        reasons.append('selected positive persons do not authorize background, complete 10-class GT, or official full-frame loss')
        if not dataset['ready_for_fit']:
            reasons.append('reviewed frame budget below 8 training / 4 historical validation; one-frame diagnostic is not fit')
    elif data_manifest is not None:
        schema = json.loads(Path(data_manifest).read_text()).get('schema')
        if schema == 'bevfusion-native-complete-data-v2':
            from .data import load_complete_dataset
            identity = load_complete_dataset(data_manifest, config)
        else:
            identity = inspect_complete_manifest(data_manifest, config)
        if not identity['loader_implemented']:
            reasons.append('v1 declaration/complete ROI has no integrated native loss masking; fit unsupported')
        if not identity['minimum_counts_met']:
            reasons.append('complete-data minimum reviewed frame budget not met')
    else:
        identity = dict(kind='synthetic_sparse_smoke_only', human_labels_used=False, source_hashes={})
        reasons.append('no complete human-reviewed training dataset supplied')
    return dict(schema='bevfusion-native-training-plan-v1', config=copy.deepcopy(config),
                data_identity=identity, scope='full_frame_native_head_training' if full else 'native_sparse_backward_qualification',
                formal_fit_supported=full, ready_for_fit=not reasons, fit_blockers=reasons,
                backward_smoke_supported=not full, native_loss_smoke_supported=full,
                backward_smoke_uses_only_synthetic_data=True,
                labels_created=False, automatic_deployment=False, ground_truth_3d_claim=False,
                fit_policy='official L full head; backbone/BN/velocity frozen; full-frame native loss only',
                sparse_precision='fp32 island', amp_scope='head float16 + GradScaler' if full else 'dense readout float16 + GradScaler; sparse FP16 unqualified',
                hardware_execution_pending=True)
