"""Cross-view target roles, projection and compensation for aircraft translation."""

import json
import numpy as np

from calibration_system.air_ground.object_fusion import (
    CO_OBSERVED, UAV_BLIND_SPOT, VEHICLE_ONLY, GlobalAirGroundObjectFuser, Observation,
    project_blindspot_to_camera, uav_observations, vehicle_merge,
)
from calibration_system.air_ground.registration import yaw_transform
from calibration_system.air_ground.uav_client import SensorFrame
from calibration_system.air_ground.vehicle_inputs import VehicleObservationCollector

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
