"""Cross-view target roles, projection and compensation for aircraft translation."""

import json
import numpy as np

from calibration_system.air_ground.object_fusion import (
    COLORS, CO_OBSERVED, LABELS, UAV_BLIND_SPOT, VEHICLE_ONLY, GlobalAirGroundObjectFuser, Observation,
    format_target_badge, project_blindspot_to_camera, uav_observations, vehicle_merge,
)
from calibration_system.air_ground.registration import yaw_transform
from calibration_system.air_ground.uav_client import SensorFrame
from calibration_system.air_ground.vehicle_inputs import VehicleObservationCollector
from calibration_system.air_ground.voxel_map import DynamicAwareVoxelMap

AXES = np.array([[0., -1., 0., 0.], [0., 0., -1., 1.0],
                 [1., 0., 0., 0.], [0., 0., 0., 1.]])


def obs(x, y, when, source, confidence=.85, camera=None, id=None):
    return Observation((x, y, .85, .6, .55, 1.70, 0.), 'person', confidence,
                       when, source, .20, camera, (200, 80, 280, 440) if camera else None, id)


def test_three_roles_vehicle_merge_and_projection():
    fuser = GlobalAirGroundObjectFuser()
    a = obs(4., .0, 1.0, 'cam+range', .8, 'cam1', 'A')
    b = obs(4.08, .03, 1.02, 'lidar', .6, id='AT')
    car = vehicle_merge([a], [b])
    assert len(car) == 1 and car[0].modality == 'cam+lidar' and car[0].camera == 'cam1'
    scene = fuser.update([*car, obs(2., -2., 1.02, 'lidar', id='B')],
                         [obs(4.04, .04, 1.07, 'fused', .70, 'uav', 1),
                          obs(7., 1.1, 1.07, 'fused', .70, 'uav', 2)], 1.12)
    assert {row.role for row in scene} == {VEHICLE_ONLY, CO_OBSERVED, UAV_BLIND_SPOT}
    fused = next(row for row in scene if row.role == CO_OBSERVED)
    assert abs(fused.confidence - .976) < .001
    assert fused.vehicle.bbox and fused.uav.bbox
    blind = next(row for row in scene if row.role == UAV_BLIND_SPOT)
    k = [[580., 0., 320.], [0., 580., 240.], [0., 0., 1.]]
    pix, bbox = project_blindspot_to_camera(blind, AXES, k, [], (640, 480))
    assert len(pix) == 8 and bbox[0] < 230 < bbox[2]
    assert 220 < pix[0][0] < 260
    later = fuser.update(car, [obs(4.05, .03, 1.18, 'fused', .70, 'uav', 1)], 1.22)
    assert next(item for item in later if item.role == CO_OBSERVED).identity == fused.identity


def test_stationary_person_has_zero_speed_from_moving_uav():
    fuser = GlobalAirGroundObjectFuser()
    t = 3.
    for step in range(16):
        t += .1
        track = dict(id=55, box=(7. - step * .22, 2., .88, .61, .61, 1.75, 0., .91), source='lidar', score=.91)
        frame = SensorFrame(t, t, None, dict(tracks_3d=(track,)), round(t * 1e9), True)
        measurements = uav_observations(frame, yaw_transform(step * .22, 0))
        fused = fuser.update((), measurements, t)
    assert len(fused) == 1 and fused[0].speed_mps < .01
    assert fused[0].role == UAV_BLIND_SPOT
    np.testing.assert_allclose(fused[0].box[:3], [7., 2., .88])
    fuser.invalidate_uav()
    assert not fuser.update((), (), t)


def test_xsim_and_bev_read_only_transform_and_freshness(tmp_path):
    prediction = tmp_path / 'predictions.jsonl'
    prediction.write_text(json.dumps(dict(source={'received_monotonic':10.},
                                          model_from_input=yaw_transform(x=1.).tolist(),
                                          pred_boxes=[[3., 2., .86, .6, .65, 1.7, 0.]],
                                          pred_scores=[.8], pred_labels=[2]))+'\n')
    collector = VehicleObservationCollector(tmp_path, prediction_path=prediction)
    tracks, available = collector.lidar_detections(10.15)
    assert available == ['XSIM']
    assert tracks[0].box[0] == 2 and tracks[0].category == 'person'
    assert collector.lidar_detections(12.) == ([], [])


def test_vehicle_reader_uses_published_history_and_camera_exchange(tmp_path):
    from types import SimpleNamespace

    from calibration_system.perception.fusion.engine import CloudFrame
    from calibration_system.perception.fusion.history import CloudHistoryWriter
    from calibration_system.perception.runtime.exchange import LatestFrameExchange

    now = 20.
    clock = lambda: now
    bearing = np.asarray(AXES)
    xyz = np.array([[4., -.15, 0.], [4., .15, .1], [1., 0., -1.3]], dtype=np.float32)
    cloud = CloudFrame(xyz, 'AT128', 'lidar-serial', 'at128_lidar', now, 'host_monotonic',
                       full_resolution=True, intensity=np.array([20., 21., 22.]))
    image = np.zeros((48, 64, 3), dtype=np.uint8)
    camera = SimpleNamespace(serial='camera-serial', width=64, height=48,
                             K=np.eye(3), D=np.zeros(5))
    session = SimpleNamespace(cameras={'cam1': camera}, lidars={'AT128': {'serial': cloud.serial}},
                              transform=lambda *_: bearing.copy(), measurement_errors=lambda *_: [])
    collector = VehicleObservationCollector(tmp_path)
    collector.calibration = lambda _: session
    with (CloudHistoryWriter(tmp_path / 'clouds', 'AT128', clock=clock) as history,
          LatestFrameExchange(tmp_path, clock=clock, frame_format='npy') as exchange):
        history.publish(cloud)
        request = exchange.publish(image, camera='cam1', serial=camera.serial, generation='live', frame_id='frame-1')
        person = dict(class_id=0, label='person', confidence=.9, bbox_xyxy=[22, 8, 38, 42],
                      track_id=7, distance_m=4., distance_quality={'status': 'accepted'},
                      position_m=[0., 0., 4.], lidar_id='AT128')
        assert exchange.write_result(request, dict(request, completed_monotonic=now, inference_ms=2.,
                                                  detections=[person], error=None))
        sample = collector.poll(now)
    assert sample.available == ('AT128', 'YOLO')
    assert not sample.points.flags.writeable and not sample.image.flags.writeable
    np.testing.assert_array_equal(sample.points[:, :3], xyz)
    np.testing.assert_array_equal(sample.image, image)
    np.testing.assert_allclose(sample.observations[0].box[:3], [4., 0., 1.])
    assert sample.detections[0][1] == 'person'
    assert collector.poll(now + 1.).points is None


def test_xsim_live_dedup_category_filter_and_badge_formatting(tmp_path):
    live = tmp_path / 'xsim_live.json'
    live.write_text(json.dumps(dict(
        state='running',
        source={'received_monotonic': 50.0},
        model_from_input=np.eye(4).tolist(),
        pred_boxes=[
            [5.0, 1.0, .85, .7, .7, 1.7, 0.],
            [5.12, 1.05, .85, .7, .7, 1.7, 0.],  # duplicate < 0.65m
            [8.0, -2.0, .75, 4.1, 1.8, 1.6, 0.],
        ],
        pred_scores=[.82, .41, .76],
        pred_labels=[2, 2, 1],
    )))
    collector = VehicleObservationCollector(tmp_path)
    collector.lidar_conf = .35
    tracks, available = collector.lidar_detections(50.2)
    assert available == ['XSIM']
    assert [t.category for t in tracks] == ['person', 'vehicle']

    collector.allowed_categories = frozenset(('person',))
    tracks_only_person, _ = collector.lidar_detections(50.2)
    assert [t.category for t in tracks_only_person] == ['person']

    fuser = GlobalAirGroundObjectFuser()
    targets = fuser.update(
        tracks,
        [obs(5.05, 1.02, 50.35, 'fused', .88, 'uav', 9), obs(6.5, 3.0, 50.35, 'lidar', .79, None, 10)],
        50.4,
    )
    by_role = {t.role: t for t in targets}
    assert set(by_role) == {VEHICLE_ONLY, CO_OBSERVED, UAV_BLIND_SPOT}
    assert format_target_badge(by_role[VEHICLE_ONLY]).startswith('[CAR] 车辆 #')
    assert format_target_badge(by_role[CO_OBSERVED]).startswith('[CAR+UAV] 行人 #')
    assert format_target_badge(by_role[UAV_BLIND_SPOT]).startswith('[UAV] 行人 #')
    assert len({COLORS[r] for r in by_role}) == 3
    assert 'CAR' in LABELS[VEHICLE_ONLY] and 'UAV' in LABELS[UAV_BLIND_SPOT]


def test_voxel_map_vehicle_visibility_toggle():
    voxels = DynamicAwareVoxelMap()
    car_pts = np.array([[2.0, 0.0, 0.5, 50.], [2.5, 0.5, 0.5, 60.]], dtype=np.float32)
    uav_pts = np.array([[6.0, 1.0, 0.5, 70.]], dtype=np.float32)
    voxels.ingest(car_pts, 'vehicle', 1.0)
    for step in range(3):
        voxels.ingest(uav_pts, 'uav', 1.1 + step * .05)
    both = voxels.snapshot(show_vehicle=True)
    uav_only = voxels.snapshot(show_vehicle=False)
    restored = voxels.snapshot(show_vehicle=True)
    assert len(both.points) == 3
    assert len(uav_only.points) == 1
    assert len(restored.points) == 3


def test_cooperative_wakeup_vru_voting_and_multirate_hold():
    fuser = GlobalAirGroundObjectFuser()
    t0 = 10.0
    # Weak CAR cyclist (0.24) + UAV fused person (0.72) within 0.25m -> wakes up as CO_OBSERVED 'person'
    weak_car_human = Observation((5.0, 0.5, .85, 1.7, .7, 1.55, 0.), 'cyclist', .24, t0, 'lidar', .15, source_id='x0')
    weak_car_clutter = Observation((11.0, -3.0, .85, .65, .65, 1.7, 0.), 'person', .23, t0, 'lidar', .15, source_id='x1')
    uav_human = Observation((5.12, 0.46, .88, .62, .62, 1.72, 0.), 'person', .72, t0, 'fused', .20, 'uav', (10, 10, 50, 90), 1)

    scene0 = fuser.update((), [uav_human], t0 + .02, weak_vehicle=[weak_car_human, weak_car_clutter])
    assert len(scene0) == 1
    target0 = scene0[0]
    assert target0.role == CO_OBSERVED
    assert target0.category == 'person'
    assert abs(target0.confidence - (1. - (1. - .24) * (1. - .72))) < 1e-4

    # Next 80ms CAR-only frame (15 Hz CAR vs 5.7 Hz UAV): holds CO_OBSERVED without flickering to VEHICLE_ONLY
    strong_car_next = Observation((5.04, 0.49, .85, 1.7, .7, 1.55, 0.), 'cyclist', .38, t0 + .10, 'lidar', .15, source_id='x0b')
    scene1 = fuser.update([strong_car_next], (), t0 + .12)
    assert len(scene1) == 1
    assert scene1[0].identity == target0.identity
    assert scene1[0].role == CO_OBSERVED
    assert scene1[0].category == 'person'
    assert scene1[0].uav is not None

    # Once UAV hold window (> 0.55s) expires without new UAV updates, cleanly becomes VEHICLE_ONLY
    strong_car_late = Observation((5.06, 0.48, .85, .65, .65, 1.7, 0.), 'person', .52, t0 + .62, 'lidar', .15, source_id='x0c')
    scene2 = fuser.update([strong_car_late], (), t0 + .64)
    assert len(scene2) == 1 and scene2[0].role == VEHICLE_ONLY

    # Marginal single-frame LiDAR clutter (< 0.45) requires 2 hits before emission
    spike1 = Observation((3.0, -2.5, .85, .65, .65, 1.7, 0.), 'person', .37, t0 + .70, 'lidar', .15, source_id='s1')
    assert all(t.identity == target0.identity for t in fuser.update([strong_car_late, spike1], (), t0 + .71))
    spike2 = Observation((3.02, -2.49, .85, .65, .65, 1.7, 0.), 'person', .38, t0 + .78, 'lidar', .15, source_id='s2')
    confirmed = fuser.update([strong_car_late, spike2], (), t0 + .79)
    assert len(confirmed) == 2


def test_unranged_2d_yolo_rescues_weak_xsim_3d_proposal(tmp_path):
    from types import SimpleNamespace
    from calibration_system.perception.runtime.exchange import LatestFrameExchange

    now = 30.0
    clock = lambda: now
    k_mat = np.array([[180., 0., 120.], [0., 180., 80.], [0., 0., 1.]])
    camera = SimpleNamespace(serial='cam-sn', width=240, height=160, K=k_mat, D=np.zeros(5))
    session = SimpleNamespace(cameras={'cam1': camera}, lidars={'AT128': {'serial': 'lidar-sn'}},
                              transform=lambda *_: AXES.copy(), measurement_errors=lambda *_: [])
    # Weak 3D proposal (score 0.24 < lidar_conf 0.35), mislabeled as cyclist by sparse LiDAR
    (tmp_path / 'xsim_live.json').write_text(json.dumps(dict(
        state='running',
        source={'received_monotonic': now},
        model_from_input=np.eye(4).tolist(),
        pred_boxes=[[4.0, 0.0, .85, .65, .65, 1.70, 0.]],
        pred_scores=[.24],
        pred_labels=[3],
    )))
    collector = VehicleObservationCollector(tmp_path)
    collector.lidar_conf = .35
    collector.calibration = lambda _: session
    image = np.zeros((160, 240, 3), dtype=np.uint8)
    with LatestFrameExchange(tmp_path, clock=clock, frame_format='npy') as exchange:
        req = exchange.publish(image, camera='cam1', serial='cam-sn', generation='live', frame_id='f1')
        # Occluded YOLO detection: high 2D confidence (0.85), but position_m is None!
        unranged_person = dict(class_id=0, label='person', confidence=.85, bbox_xyxy=[92, 42, 148, 158],
                               track_id=12, distance_m=None, distance_quality={'status': 'no_points'},
                               position_m=None, lidar_id=None)
        assert exchange.write_result(req, dict(req, completed_monotonic=now, inference_ms=2.,
                                               detections=[unranged_person], error=None))
        sample = collector.poll(now)

    assert len(sample.observations) == 1
    rescued = sample.observations[0]
    assert rescued.modality == 'cam+lidar'
    assert rescued.category == 'person'
    assert rescued.camera == 'cam1'
    assert abs(rescued.confidence - (1. - (1. - .85) * (1. - .24))) < 1e-4
    np.testing.assert_allclose(rescued.box[:3], [4.0, 0.0, .85])
    assert not sample.weak_observations
