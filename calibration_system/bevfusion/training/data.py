"""CPU-only, hash-bound complete-frame loader; never upgrades partial reviews."""
import json
from pathlib import Path

import numpy as np

from .contract import NATIVE_CLASSES, _reference, sha_file

POINT_RANGE = [-54., -54., -5., 54., 54., 3.]
POINT_FEATURES = ['x', 'y', 'z', 'measured_intensity', 'time_lag_s']
BOX_FORMAT = 'x,y,z_bottom,dx,dy,dz,yaw'


def verify_hashes(hashes):
    for path, digest in hashes.items():
        if sha_file(path) != digest:
            raise ValueError('sealed training source changed: ' + path)


def read_points(path):
    path = Path(path)
    if path.suffix != '.npy' or path.stat().st_size > 41_000_000:
        raise ValueError('bounded float32 Nx5 .npy model-reference points required')
    points = np.load(path, allow_pickle=False)
    if (points.dtype != np.float32 or points.ndim != 2 or points.shape[1] != 5
            or not 1 <= len(points) <= 2_000_000 or not np.isfinite(points).all()):
        raise ValueError('finite nonempty float32 Nx5 measured points required')
    inside = ((points[:, :3] >= POINT_RANGE[:3]) & (points[:, :3] < POINT_RANGE[3:])).all(1)
    if not inside.any():
        raise ValueError('no points within official model range')
    return np.ascontiguousarray(points)


def load_complete_dataset(path, config):
    """v2 only: full frame, all native classes, full model range, human receipt.

    Complete ROI is intentionally unsupported: the official dense heatmap loss
    supervises every cell, so an ROI declaration alone cannot implement ignore.
    Points are already in the sealed model reference; no transform is guessed.
    """
    path = Path(path).resolve(strict=True)
    raw = json.loads(path.read_text())
    if (raw.get('schema') != 'bevfusion-native-complete-data-v2'
            or raw.get('scope') != 'full_frame' or raw.get('complete') is not True
            or raw.get('classes') != NATIVE_CLASSES or raw.get('box_format') != BOX_FORMAT
            or raw.get('point_features') != POINT_FEATURES or raw.get('coordinate_frame') != 'model_reference'
            or raw.get('supervised_point_cloud_range') != POINT_RANGE
            or not isinstance(raw.get('frames'), list) or not 1 <= len(raw['frames']) <= 10000):
        raise ValueError('complete full-frame v2 native 10-class manifest required; partial/ROI supervision refused')
    frames, seen, clouds, scenes = [], set(), set(), {}
    hashes = {str(path): sha_file(path)}
    counts = {role: dict(frames=0, objects=0, empty_frames=0) for role in ('training', 'historical_validation_seen')}
    for item in raw['frames']:
        scene, fid, role = item.get('scene'), item.get('frame_id'), item.get('role')
        if (not isinstance(scene, str) or not scene or not isinstance(fid, str) or not fid
                or role not in counts or (scene, fid) in seen):
            raise ValueError('unique scene/frame and explicit training/historical_validation_seen role required')
        if scene in scenes and scenes[scene] != role:
            raise ValueError('scene split leakage')
        scenes[scene] = role
        seen.add((scene, fid))
        refs, frame_hashes = {}, {}
        for key in ('points', 'labels', 'geometry_profile', 'review'):
            ref = _reference(path.parent, item[key])
            refs[key] = str(ref)
            frame_hashes[str(ref)] = item[key]['sha256']
        if item['points']['sha256'] in clouds:
            raise ValueError('duplicate point input / split leakage cannot inflate frame budget')
        clouds.add(item['points']['sha256'])
        hashes.update(frame_hashes)
        geometry = json.loads(Path(refs['geometry_profile']).read_text())
        if (geometry.get('model_id') != 'bevfusion_nuscenes' or geometry.get('axes') != 'x_forward_y_left_z_up'
                or geometry.get('units') != 'm'):
            raise ValueError('sealed BEVFusion metric geometry profile required')
        labels = json.loads(Path(refs['labels']).read_text())
        review = json.loads(Path(refs['review']).read_text())
        for document in (labels, review):
            if (document.get('scene') != scene or document.get('frame_id') != fid
                    or document.get('scope') != 'full_frame' or document.get('complete') is not True
                    or document.get('classes') != NATIVE_CLASSES
                    or document.get('coordinate_frame') != 'model_reference'
                    or document.get('supervised_point_cloud_range') != POINT_RANGE
                    or any(document.get(key + '_sha256') != item[key]['sha256'] for key in ('points', 'geometry_profile'))):
                raise ValueError('full-frame labels/review scope/source identity mismatch')
        if (labels.get('schema') != 'bevfusion-native-full-frame-labels-v1' or labels.get('box_format') != BOX_FORMAT
                or not isinstance(labels.get('objects'), list) or len(labels['objects']) > 1000
                or review.get('schema') != 'agps-bevfusion-complete-3d-review-v2'
                or review.get('action') != 'explicit_complete_3d_review' or review.get('human_verified') is not True
                or review.get('labels_sha256') != item['labels']['sha256']
                or not isinstance(review.get('reviewer'), str) or not review['reviewer'].strip()):
            raise ValueError('explicit complete-frame human receipt and native labels required')
        boxes, classes, ids = [], [], set()
        for obj in labels['objects']:
            oid, name, box = obj.get('id'), obj.get('class_name'), obj.get('box')
            if (not isinstance(oid, str) or not oid or oid in ids or name not in NATIVE_CLASSES
                    or obj.get('review_status') != 'confirmed' or not isinstance(box, list) or len(box) != 7
                    or any(type(v) not in (float, int) for v in box)):
                raise ValueError('unique confirmed native-class 7D object required')
            b = np.asarray(box, dtype=np.float64)
            gravity_center = b[:3] + [0., 0., b[5] / 2]
            if (not np.isfinite(b).all() or np.any(np.abs(b) > np.finfo(np.float32).max) or np.any(b[3:6] <= 0)
                    or np.any(gravity_center < POINT_RANGE[:3]) or np.any(gravity_center >= POINT_RANGE[3:])):
                raise ValueError('invalid/nonfinite/out-of-range confirmed box')
            ids.add(oid); boxes.append(box); classes.append(NATIVE_CLASSES.index(name))
        read_points(refs['points'])  # Gate actual arrays before importing torch.
        counts[role]['frames'] += 1
        counts[role]['objects'] += len(boxes)
        counts[role]['empty_frames'] += int(not boxes)
        frames.append(dict(scene=scene, frame_id=fid, role=role, points_path=refs['points'],
                           boxes=boxes, labels=classes, source_hashes=frame_hashes, review=review))
    enough = (counts['training']['frames'] >= config['minimum_train_frames']
              and counts['historical_validation_seen']['frames'] >= config['minimum_validation_frames'])
    verify_hashes(hashes)
    return dict(kind='complete_native_full_frames', manifest_path=str(path), scope='full_frame', complete=True,
                counts=counts, minimum_counts_met=enough, loader_implemented=True, declaration_only=False,
                source_hashes=hashes, frames=frames, independent_qa=False, automatic_deployment=False,
                velocity_supervised=False)
