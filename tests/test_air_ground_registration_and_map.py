"""Stationary car reference, moving aircraft and foreground map regression."""

import time

import numpy as np
from scipy.spatial.transform import Rotation

from calibration_system.air_ground.registration import (
    GravityConstrainedBBS3D, UavSubmapBuilder, VehicleStaticReference, inverse,
    rigid, smooth_se3, transform_points, yaw_transform,
)
from calibration_system.air_ground.voxel_map import CO_OBSERVED, UAV_BLIND_SPOT, DynamicAwareVoxelMap


def lab():
    axis = np.arange(-4, 8, .16)
    across = np.arange(-5, 5, .16)
    z = np.arange(0, 2.95, .14)
    floor = [(x, y, 0.) for x in axis for y in across]
    walls = [(x, y, h) for x in axis for y in (-5., 5.) for h in z]
    walls += [(x, y, h) for x in (-4., 8.) for y in across for h in z]
    wall = [(x, y, h) for x in np.arange(2.1, 5.8, .14) for y in (-1.8,) for h in z[:14]]
    partition = [(4.9, y, h) for y in np.arange(1.7, 4.9, .13) for h in z[:18]]
    pillars = [(x + .30*np.cos(a), y + .30*np.sin(a), h) for x, y in ((2.1,.27),(6.45,2.9))
               for a in np.linspace(0, 2*np.pi, 30) for h in z]
    return np.asarray(floor + walls + wall + partition + pillars)


def test_full_rotation_global_solution_and_incremental_drift():
    room = lab()
    front = room[(room[:, 0] >= 0) & (np.abs(room[:, 1]) <= 1.7 * room[:, 0])].copy()
    front[:, 2] -= 1.55
    reference = VehicleStaticReference()
    for _ in range(10):
        reference.add(front)
    assert reference.ready
    np.testing.assert_allclose(reference.world_from_lidar[:3, 3], [0, 0, 1.55], atol=.01)
    true = yaw_transform(-2.8, 2.3, 0, 119)
    source = transform_points(inverse(true), room)
    tick = time.monotonic()
    alignment = GravityConstrainedBBS3D().align(reference, source)
    assert alignment is not None
    assert np.linalg.norm(alignment.matrix[:3, 3] - true[:3, 3]) < .03
    difference = Rotation.from_matrix((inverse(true) @ alignment.matrix)[:3, :3]).magnitude()
    assert np.degrees(difference) < .5
    assert alignment.residual_m < .03
    assert time.monotonic() - tick < 10
    seeded = yaw_transform(.05, -.055, .025, .8) @ true
    corrected = GravityConstrainedBBS3D().align(reference, source, seeded)
    assert corrected is not None
    blended = smooth_se3(seeded, corrected.matrix)
    assert np.linalg.norm(blended[:3, 3] - true[:3, 3]) < np.linalg.norm(seeded[:3, 3] - true[:3, 3])


def test_submap_uses_pose_and_rejects_motion_without_odom():
    ref = UavSubmapBuilder()
    xyz = np.array([[3., 0., .6], [3., 1., .6]])
    assert ref.push(xyz, {}, 1.) is None
    def meta(x, reset):
        return {'registration_cloud': True, 'pose': {'floor_valid': True}, 'odom': {
            'valid': True, 'reset_id': reset, 'pos_m': [x, 0., 0.],
            'body_from_ground_frame': rigid(), 'quat_xyzw': [0, 0, 0, 1],
        }}
    np.testing.assert_allclose(ref.push(xyz, meta(10, 0), 2.), np.eye(4))
    ref.push(xyz - [1., 0., 0.], meta(11, 0), 2.1)
    np.testing.assert_allclose(ref.points(), xyz)
    ref.push(xyz, meta(12, 1), 2.2)
    assert len(ref.frames) == 1


def test_ghost_points_do_not_persist_and_blindness_is_labeled():
    world = DynamicAwareVoxelMap()
    static = np.array([[2., 1., 1., 40.], [2., 2., 1., 40.]])
    world.ingest(static[:1], 'vehicle', 1.)
    person = np.array([[3., 0., .8, 1.]])
    for i in range(4):
        current = person + [i * .15, 0., 0., 0.]
        box = [*current[0, :3], .55, .55, 1.7, 0.]
        world.ingest(np.concatenate((static, current)), 'uav', 1.1 + i * .12, [box])
        assert len(world.snapshot().foreground) == 1
    view = world.snapshot()
    assert len(view.points) == 2
    assert set(view.classes) == {CO_OBSERVED, UAV_BLIND_SPOT}
    assert not view.points.flags.writeable
    world.clear_uav()
    assert len(world.snapshot().points) == 1
