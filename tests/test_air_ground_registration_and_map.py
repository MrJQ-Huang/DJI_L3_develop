"""Stationary car reference, moving aircraft and foreground map regression."""

import time

import numpy as np
from scipy.spatial.transform import Rotation

from calibration_system.air_ground import registration
from calibration_system.air_ground.registration import (
    Alignment, GravityConstrainedBBS3D, RegistrationEngine, UavSubmapBuilder, VehicleStaticReference,
    inverse, refine_point_to_plane, rigid, smooth_se3, transform_points, yaw_transform,
)
from calibration_system.air_ground.runtime import FusionRuntime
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


def test_near_panel_excludes_hidden_walls_from_icp_denominator():
    def plane(x, y, z):
        return np.stack(np.meshgrid(x, y, z, indexing='ij'), axis=-1).reshape(-1, 3)

    floor = plane(np.arange(.35, 4., .14), np.arange(-2.5, 2.5, .14), [0.])
    panel = plane([1.8], np.arange(-.95, .67, .07), np.arange(.2, 2.77, .08))
    corner = plane(np.arange(1.8, 3.3, .07), [.68], np.arange(.2, 2.7, .08))
    visible_room = np.concatenate((floor, panel, corner))
    hidden_room = plane(np.linspace(6.4, 8.5, 17), np.arange(-2.1, 1.9, .08), np.arange(.5, 2.6, .08))
    ref = VehicleStaticReference(frames=1)
    assert ref.add(visible_room - [0, 0, 1.55])
    visible = ref.potentially_visible(np.array([[1.65, 0, 1.5], [6.5, 0, 1.5], [6.5, -5, 1.5]]))
    np.testing.assert_array_equal(visible, [True, False, True])
    seed = yaw_transform(x=.02, y=-.025, yaw_deg=.4)
    source = np.concatenate((visible_room, hidden_room))
    estimated = refine_point_to_plane(ref, source, seed)
    assert estimated.valid and estimated.inlier_ratio > .80
    np.testing.assert_allclose(estimated.matrix, np.eye(4), atol=.02)
    ref._ray_ranges = None
    assert not refine_point_to_plane(ref, source, seed).valid


def test_guided_admission_and_forced_pose_with_freshness_guard(monkeypatch):
    reference = VehicleStaticReference()
    reference.tree = object()
    engine = RegistrationEngine(reference)
    runtime = FusionRuntime(None, engine)
    try:
        now = 10.
        engine.latest_pose, engine.last_valid = np.eye(4), now
        runtime._handle('coarse', False)
        weak = Alignment(engine.manual.copy(), .13, .35, 1e-6)
        monkeypatch.setattr(registration, 'refine_point_to_plane', lambda *_: weak)
        assert engine.matcher.align(reference, np.empty((0, 3)), weak.matrix) is None
        engine.tick(now)
        engine.future[1].result(timeout=1.)
        engine.tick(now + .01)
        assert engine.state == 'LOCKED' and engine.alignment.mode == 'guided'

        runtime._handle('adjust', ((.2, -.1, 0., 5.), True))
        expected = yaw_transform(.2, -.1, 0., 5.) @ weak.matrix
        engine.tick(now + .02)
        runtime._handle('adjust', ((0., 0., 0., 0.), True))
        assert engine.state == 'LOCKED' and engine.alignment.mode == 'forced'
        np.testing.assert_array_equal(engine.alignment.matrix, expected)
        engine.last_valid = now + .8
        engine.tick(now + .8)
        assert engine.future is None
        np.testing.assert_array_equal(engine.world_from_ground(), expected)
        engine.tick(now + 1.5)
        assert engine.state == 'DEGRADED' and engine.alignment is None
    finally:
        runtime.close()


def test_dynamic_aabb_only_clears_exact_rotated_box_and_preserves_vehicle():
    center = np.array([-2.025, -1.025, .525])
    shared = center
    covered = center + [.50, .50, 0.]
    outside = center + [.45, -.45, 0.]
    world = DynamicAwareVoxelMap()
    world.ingest(np.array([shared]), 'vehicle', 0.)
    for stamp in (1., 1.1, 1.2):
        world.ingest(np.array([shared, covered, outside]), 'uav', stamp)
    box = (*center, 1.6, .2, .8, np.pi / 4)
    world.ingest(np.empty((0, 3)), 'uav', 1.3, (box,))
    view = world.snapshot()
    ids = dict(zip(world.keys, view.classes))
    shared_id, covered_id, outside_id = world._keys(np.array([shared, covered, outside]))
    assert ids[shared_id] == 1
    assert covered_id not in ids
    assert ids[outside_id] == UAV_BLIND_SPOT


def test_ingest_400k_voxels_under_10ms():
    grid = (np.indices((220, 100, 20)).reshape(3, -1).T.astype(np.float32) + .5) * .05
    world = DynamicAwareVoxelMap()
    world.ingest(grid[:18_000], 'vehicle', 0.)
    for stamp in (1., 1.1, 1.2):
        world.ingest(grid[18_000:], 'uav', stamp)
    rng = np.random.default_rng(42)
    durations = []
    for index in range(24):
        points = grid[rng.choice(len(grid), 5_500, replace=False)].copy()
        points[:380, 0] += 12. + .05 * index
        boxes = [(1. + .03 * index, 2., .65, .6, .4, 1.6, .8),
                 (5., 1.2, .6, .5, .7, 1.5, .6)]
        start = time.thread_time_ns()
        world.ingest(points, 'uav', 1.3 + .1 * index, boxes)
        durations.append((time.thread_time_ns() - start) / 1e6)
        assert np.count_nonzero(world.bits) >= 400_000
    assert max(durations) < 10., durations
