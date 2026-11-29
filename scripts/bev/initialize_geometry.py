#!/usr/bin/env python3
"""Fit a stationary floor and create an explicitly provisional front BEV frame.

The frame is virtual: XY at the AT128 origin, X its installed forward axis,
leveled against the observed floor. Ground height is a diagnostic prior from
five bundled near-field road samples, not a surveyed vehicle/base transform.
"""
import argparse
import hashlib
import io
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
import numpy as np
from calibration_system.perception.calibration import load_session
from calibration_system.perception.fusion.inputs import load_cloud
from calibration_system.perception.runtime.exchange import atomic_bytes, atomic_json


def ground_fit(points, *, height, near_x=1., far_x=15., half_width=8., band=.45):
    points = np.asarray(points, float)
    finite = np.isfinite(points).all(1)
    region = (finite & (points[:, 0] > near_x) & (points[:, 0] < far_x)
              & (np.abs(points[:, 1]) < half_width)
              & (points[:, 2] > -height-band) & (points[:, 2] < -height+band))
    candidates = points[region]
    if len(candidates) < 500:
        raise ValueError('Insufficient floor candidates; keep sensor stationary on a flat surface')
    rng = np.random.default_rng(20261105)
    sample = candidates[rng.choice(len(candidates), min(12000, len(candidates)), replace=False)]
    best = None
    for _ in range(200):
        a, b, c = sample[rng.choice(len(sample), 3, replace=False)]
        normal = np.cross(b-a, c-a)
        length = np.linalg.norm(normal)
        if length < 1e-8:
            continue
        normal /= length
        if normal[2] < 0:
            normal = -normal
        if normal[2] < .97:
            continue
        offset = float(-normal @ a)
        score = int((np.abs(sample @ normal + offset) < .03).sum())
        if best is None or score > best[0]:
            best = score, normal, offset
    if best is None:
        raise ValueError('No floor plane consistent with installed +Z up')
    _, normal, offset = best
    inliers = candidates[np.abs(candidates @ normal + offset) < .03]
    center = inliers.mean(0)
    _, _, vh = np.linalg.svd(inliers-center, full_matrices=False)
    normal = vh[-1] if vh[-1, 2] > 0 else -vh[-1]
    offset = float(-normal @ center)
    residual = np.abs(inliers @ normal + offset)
    evidence = dict(plane=[*normal.tolist(), offset], candidate_count=len(candidates),
                    inlier_count=len(inliers), support_fraction=len(inliers)/len(candidates),
                    rms_m=float(np.sqrt(np.mean(residual**2))), p95_m=float(np.percentile(residual, 95)),
                    tilt_deg=float(np.degrees(np.arccos(np.clip(normal[2], -1, 1)))))
    if len(inliers) < 500 or evidence['support_fraction'] < .2 or evidence['rms_m'] > .025:
        raise ValueError('Weak floor fit; no provisional geometry produced')
    if abs(offset-height) > .25:
        raise ValueError('Fitted floor disagrees with installation estimate by over 25 cm')
    return evidence


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--cloud', type=Path, default=ROOT / 'data/perception/runtime/clouds/AT128.npz')
    parser.add_argument('--session', type=Path, default=ROOT / 'data/calibration_integrated/sessions/rig10_dual_lidar_20261029_094139_071969')
    parser.add_argument('--output', type=Path, default=ROOT / 'data/bev/geometry/front_at128_trial')
    args = parser.parse_args()
    estimate = json.loads((ROOT / 'deploy/bev_lcl/configs/installation_estimate.json').read_text())
    session = load_session(args.session)
    if session.measurement_scope('cam1', 'AT128') != 'local_direct' or session.measurement_errors('cam1', 'AT128'):
        raise ValueError('Current cam1–AT128 direct calibration is not authorized')
    payload = args.cloud.read_bytes()
    if len(payload) > 64*1024**2:
        raise ValueError('Cloud exceeds diagnostic input budget')
    args.output.mkdir(parents=True, exist_ok=True)
    snapshot = args.output / 'measurement-cloud.npz'
    atomic_bytes(snapshot, payload)
    cloud = load_cloud(snapshot)
    lidar = session.lidars['AT128']
    if (cloud.serial != lidar['serial'] or cloud.frame_id != lidar['frame'] or not cloud.full_resolution
            or cloud.unit != 'm' or cloud.intensity is None or cloud.intensity_convention != 'raw_measured'):
        raise ValueError('Expected bound full-resolution AT128 cloud with measured intensity')
    fit = ground_fit(cloud.xyz, height=estimate['height_m'])
    original = ROOT / 'data/bev/bundles/20261105/bev_vehicle_bundle'
    roads = []
    for frame in sorted((original / 'fixtures').glob('*/frame.json')):
        record = json.loads(frame.read_text())
        points = np.fromfile(frame.parent / 'lidar.bin', np.float32).reshape(-1, 4)[:, :3]
        transform = np.asarray(record['mmbev']['lidar_to_reference'], float)
        points = points @ transform[:3, :3].T + transform[:3, 3]
        road = ground_fit(points, height=.5, far_x=5., half_width=3., band=.7)
        roads.append(dict(frame=frame.parent.name, **road))
    if len(roads) != 5:
        raise ValueError('Expected all five source fixtures for diagnostic reference height')
    virtual_height = float(np.median([r['plane'][3] for r in roads]))
    normal = np.asarray(fit['plane'][:3])
    forward = np.array([1., 0., 0.])
    forward -= normal * (normal @ forward)
    forward /= np.linalg.norm(forward)
    left = np.cross(normal, forward)
    transform = np.eye(4)
    transform[:3, :3] = np.stack([forward, left, normal])
    transform[2, 3] = fit['plane'][3] - virtual_height
    cam = session.cameras['cam1']
    measurement = dict(installation_estimate=estimate, floor_fit=fit,
        measured_cloud=dict(path=snapshot.name, sha256=hashlib.sha256(payload).hexdigest(),
            timestamp=cloud.timestamp, clock_domain=cloud.clock_domain,
            ros_header_timestamp=cloud.ros_header_timestamp, received_unix=cloud.received_unix),
        reference_height_policy='median near-field ground-plane intercept of five bundled samples; provisional domain alignment',
        reference_height_m=virtual_height, reference_samples=roads,
        intensity_policy='Preserve measured values (scale=1 offset=0); no claim of cross-sensor intensity calibration',
        vehicle_base_transform_known=False)
    profile = dict(version=1, model_id='frozen_six_mode', model_ref='trial_front_virtual_reference',
        axes='x_forward_y_left_z_up', units='m', measurement_method='ground_plane_fit', qa_status='trial',
        lidar=dict(lidar_id='AT128', serial=lidar['serial'], frame_id=lidar['frame']),
        camera=dict(serial=cam.serial, width=cam.width, height=cam.height, orientation=cam.orientation),
        T_model_from_lidar=transform.tolist(),
        ground_alignment=dict(plane_lidar=fit['plane'], ground_z_model_m=-virtual_height),
        intensity=dict(input_convention='raw_measured', scale=1., offset=0.),
        camera_input='undistort_raw_to_same_K', measurement=measurement)
    evidence_path = args.output / 'measurement.json'
    atomic_json(evidence_path, profile)
    profile['evidence'] = dict(path=evidence_path.name, sha256=hashlib.sha256(evidence_path.read_bytes()).hexdigest())
    atomic_json(args.output / 'profile.json', profile)
    print(json.dumps(dict(qa_status='trial', profile=str(args.output/'profile.json'),
        estimated_height_m=estimate['height_m'], fitted_floor_distance_m=fit['plane'][3],
        rms_m=fit['rms_m'], virtual_reference_height_m=virtual_height), ensure_ascii=False))


if __name__ == '__main__':
    main()
