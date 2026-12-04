"""Exercise the main window with a complete independently encoded dual-end replay."""

import json
import os
from pathlib import Path
import runpy
from types import SimpleNamespace
import time
from unittest.mock import call, patch

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')

import cv2
import lz4.frame
import numpy as np
from PyQt5.QtTest import QTest
from PyQt5.QtWidgets import QApplication

from calibration_system.air_ground.object_fusion import CO_OBSERVED, Observation, UAV_BLIND_SPOT, VEHICLE_ONLY
from calibration_system.air_ground.page import AirGroundPage
from calibration_system.air_ground.recorder import SessionRecorder
from calibration_system.air_ground.runtime import FusionRuntime
from calibration_system.air_ground.uav_client import CAMERA_INFO, LENGTH, POINTS, RGB, STATUS
from calibration_system.air_ground.vehicle_inputs import VehicleObservationCollector
from calibration_system.air_ground.voxel_map import UAV_BLIND_SPOT as BLIND_VOXEL
from calibration_system.integrated_calibration.page import IntegratedCalibrationPage
from calibration_system.perception.calibration.session import CalibrationSession, CameraCalibration
from calibration_system.ui.main_window import JointCalibrationWindow, PAGE_AIR_GROUND


def make_bag(path):
    tests = Path(__file__).resolve().parents[1]
    lab = runpy.run_path(str(tests / 'test_air_ground_registration_and_map.py'))['lab']
    Writer = runpy.run_path(str(tests / 'test_air_ground_uav_client.py'))['Writer']

    def header(index):
        w = Writer()
        w.put('iI', 4, 100 + index // 10, index % 10 * 100_000_000)
        w.string('lab')
        return w

    def metadata(body, value):
        return LENGTH.pack(len(body)) + body + json.dumps(value).encode()

    def cloud(index, xyzi, value):
        w = header(index)
        w.put('III', 4, 1, len(xyzi), 4)
        for i, axis in enumerate(('x', 'y', 'z', 'intensity')):
            w.string(axis)
            w.put('I', 4, i * 4)
            w.put('B', 1, 7)
            w.put('I', 4, 1)
        w.put('B', 1, 0)
        w.put('II', 4, 16, xyzi.nbytes)
        w.blob(xyzi.tobytes())
        w.put('B', 1, 1)
        return metadata(b'\0' + lz4.frame.compress(w.wire()), value)

    room = lab()
    room = np.column_stack((room, np.ones(len(room)))).astype('<f4')
    car = room[(room[:, 0] >= 0) & (np.abs(room[:, 1]) <= 1.65 * room[:, 0])].copy()
    car[:, 2] -= 1.55
    frame = np.zeros((160, 240, 3), dtype=np.uint8)
    frame[:] = (50, 90, 120)
    jpeg = cv2.imencode('.jpg', frame)[1].tobytes()
    k = [100, 0, 120, 0, 100, 80, 0, 0, 1]
    optical = np.array([[0., -1., 0., 0.], [0., 0., -1., 0.],
                        [1., 0., 0., 0.], [0., 0., 0., 1.]])
    camera = header(0)
    camera.put('II', 4, 160, 240)
    camera.string('plumb_bob')
    camera.put('I', 4, 5)
    camera.put('35d', 8, *([0.] * 5 + k + np.eye(3).ravel().tolist() + [0.] * 12))
    camera.put('5I', 4, *([0] * 5))
    camera.put('I', 4, 0)
    camera.put('B', 1, 0)
    def target(x, y, stamp, source_id):
        return dict(box=[x, y, -.65, .55, .55, 1.7, 0], category='person',
                    confidence=.82, stamp=stamp, modality='cam+lidar', std_m=.18,
                    camera='cam1', bbox=[80, 50, 119, 120], source_id=source_id)

    writer = SessionRecorder(path, clock=lambda: 0.)
    writer.packet(STATUS, b'{"model":"session","state":"connected","version":2,"capabilities":["lio","registration_cloud"]}', 0.)
    writer.packet(CAMERA_INFO, camera.wire(), 0.)
    for i in range(55):
        stamp = i * .10
        x = 0.30 + i * .004
        uav = room - np.array([x, 0, 0, 0], '<f4')
        pose = dict(level_from_lidar=np.eye(3).tolist(), floor_valid=True,
                    uav_height_m=1.2, roll_deg=0., pitch_deg=0.)
        odom = dict(valid=True, reset_id=1, quat_xyzw=[0, 0, 0, 1], pos_m=[x, 0, 0],
                    body_from_ground_frame=np.eye(4).tolist())
        tracks = [dict(id=n, box=[a-x, b, .90, .55, .55, 1.7, 0., .8], source='fused', score=.85)
                  for n, a, b in ((1, 4.0, 1.5), (2, 5.1, -2.2))]
        writer.vehicle(dict(points=car, image=frame, optical_from_lidar=optical),
                       dict(sample_time=stamp, vehicle=dict(stamp=stamp, camera='cam1', image_stamp=stamp,
                           k=k, distortion=[0.] * 5, detections=[], available=['AT128','YOLO','XSIM'],
                           diagnostic='', observations=[target(2.2, -.3, stamp, 3), target(4.0, 1.5, stamp, 4)])), stamp)
        writer.packet(POINTS, cloud(i, uav, dict(registration_cloud=True, pose=pose, odom=odom,
                      tracks_3d=tracks, extrinsics=dict(rotation_deg=[0, 0, 0], translation_m=[0, 0, 0]))), stamp)
        w = header(i)
        w.string('jpeg')
        w.blob(jpeg)
        writer.packet(RGB, metadata(w.wire(), {'boxes_2d': [[72, 56, 92, 105, .9, -1]]}), stamp)
        time.sleep(.002)
    writer.close()
    assert not writer.error and not writer.dropped


def test_navigation_replay_projection_selection_and_shutdown(tmp_path):
    bag = tmp_path / 'dual-replay'
    make_bag(bag)
    app = QApplication.instance() or QApplication([])
    args = SimpleNamespace(square_mm=50, radar_points=tmp_path / 'radar.csv', radar_workspace=tmp_path,
                           mvs_root=tmp_path, output_dir=None, intrinsics=None, serial=None,
                           air_ground_replay=bag)
    with (patch('calibration_system.ui.main_window.load_sdk', side_effect=RuntimeError('test')),
          patch.object(JointCalibrationWindow, 'start_radar', autospec=True),
          patch.object(IntegratedCalibrationPage, 'refresh_devices')):
        window = JointCalibrationWindow(args)
        page = window.air_ground_page
        try:
            window.resize(1280, 720)
            window.show()
            window.page_buttons[PAGE_AIR_GROUND].click()
            assert window.pages.currentIndex() == PAGE_AIR_GROUND
            assert window.page_title.text() == '空地协同'
            assert window.pages.currentWidget().horizontalScrollBar().maximum() == 0
            assert page.map_view.gl is None
            assert page.drawer_button.isChecked() and page.tabs.isVisible()
            page.presentation.click()
            assert not page.drawer_button.isChecked() and not page.tabs.isVisible()
            page.presentation.click()
            assert page.drawer_button.isChecked() and page.tabs.isVisible()
            page.drawer_button.click()
            page.presentation.click()
            page.presentation.click()
            assert not page.drawer_button.isChecked() and not page.tabs.isVisible()
            window.sidebar_toggle_button.click()
            app.processEvents()
            assert window.pages.currentWidget().horizontalScrollBar().maximum() == 0
            with patch('calibration_system.xsim_pointpillars.gui_runtime.driver_port_in_use', return_value=True), \
                    patch.object(window.lidar_page, 'start') as at128_start:
                page.vehicle_requested.emit('AT128')
                at128_start.assert_not_called()
            end = time.monotonic() + 7.5
            roles = {VEHICLE_ONLY, CO_OBSERVED, UAV_BLIND_SPOT}
            while time.monotonic() < end:
                app.processEvents()
                state = page.runtime.latest.read()
                if (state.registration_state == 'LOCKED' and roles == {t.role for t in state.targets}
                        and BLIND_VOXEL in state.map.classes and state.vehicle_projections
                        and state.uav_projections and page.track_table.rowCount() == 3):
                    break
                QTest.qWait(20)
            assert state.registration_state == 'LOCKED', (page.status.text(), state.diagnostic)
            assert roles == {t.role for t in state.targets}
            assert BLIND_VOXEL in state.map.classes
            assert len(state.trail) >= 3
            assert max(t.speed_mps for t in state.targets) < .20
            assert state.vehicle_projections and state.uav_projections
            row = next(i for i, target in enumerate(state.targets) if target.role == UAV_BLIND_SPOT)
            page.track_table.cellClicked.emit(row, 0)
            assert page.map_view.state.selected == state.targets[row].identity
            assert any(projection[-1] for projection in page.vehicle_view.projections)
            assert any(projection[-1] for projection in page.uav_view.projections)
            assert not page.map_view.grab().isNull()
        finally:
            window.close()
            app.processEvents()
        assert not page.runtime._thread.is_alive()
        assert not page.runtime.client._thread.is_alive()


def test_authorized_preview_projection_without_yolo_exchange(tmp_path):
    app = QApplication.instance() or QApplication([])
    now = time.monotonic()
    optical = np.array([[0., -1., 0., 0.], [0., 0., -1., 1.4], [1., 0., 0., 0.], [0., 0., 0., 1.]])
    intrinsic = np.array([[180., 0., 120.], [0., 181., 80.], [0., 0., 1.]])
    distortion = np.array([.01, 0., 0., 0., 0.])
    collector = VehicleObservationCollector(tmp_path)
    collector.session = CalibrationSession(
        'bench', {'cam1': CameraCalibration('SN1', 240, 160, intrinsic, distortion, 'cam1_optical')},
        {'AT128': {}}, {}, direct_transforms={('cam1', 'AT128'): optical},
    )
    runtime = FusionRuntime(collector)
    registration = runtime.registration
    registration.reference.tree = object()
    registration.reference.world_from_lidar = np.eye(4)
    registration.latest_pose, registration.last_valid = np.eye(4), now
    registration.reseed(np.eye(4), force=True)
    runtime._last_uav = (Observation((4., 0., .85, .55, .55, 1.7, 0.), 'person', .85, now,
                                    'fused', .2, source_id=1),)
    owner = SimpleNamespace(overview_page=SimpleNamespace(
        _slot_serials=['SN1'], _raw_frames={'SN1': (np.zeros((160, 240, 3), np.uint8), now, None)},
    ))
    page = AirGroundPage(tmp_path, runtime=runtime,
                         raw_frame=lambda cam: JointCalibrationWindow._air_ground_raw_frame(owner, cam))
    try:
        runtime._step(now, '')
        snapshot = runtime.latest.read()
        assert not (tmp_path / 'requests').exists() and snapshot.vehicle.image is None
        assert snapshot.vehicle.projection_size == (240, 160)
        np.testing.assert_array_equal(snapshot.vehicle.k, intrinsic.ravel())
        np.testing.assert_array_equal(snapshot.vehicle.distortion, distortion)
        np.testing.assert_array_equal(snapshot.vehicle.optical_from_lidar, optical)
        page.present(snapshot)
        assert '手动位姿强制锁定' in page.status.text()
        assert page.vehicle_view.frame.width() == 240
        assert len(page.vehicle_view.projections) == 1
        assert 'UAV 透视补盲' in page.vehicle_view.projections[0][4]
        assert not page.vehicle_view.rectangles

        owner.overview_page._raw_frames['SN1'] = (np.zeros((160, 241, 3), np.uint8), now, None)
        page.present(snapshot)
        assert page.vehicle_view.frame.width() == 241 and not page.vehicle_view.projections
        owner.overview_page._slot_serials[0] = 'SN2'
        owner.overview_page._raw_frames['SN2'] = (np.zeros((160, 240, 3), np.uint8), now, None)
        page.present(snapshot)
        assert page.vehicle_view.frame.width() == 240 and not page.vehicle_view.projections

        collector.session.local_errors[('cam1', 'AT128')] = ['qa_rejected']
        runtime._step(now, '')
        assert not runtime.latest.read().vehicle_projections
    finally:
        page.close()
        app.processEvents()


def test_default_startup_only_enables_vehicle_cloud_and_interactive_toggles(tmp_path):
    app = QApplication.instance() or QApplication([])
    page = AirGroundPage(tmp_path)
    try:
        # Default: ONLY vehicle point cloud is ON; XSIM, camera, YOLO, and UAV are OFF
        assert page.car_cloud_check.isChecked() and page.car_cloud_button.isChecked()
        assert not page.xsim_toggle.isChecked()
        assert not page.car_cam_toggle.isChecked()
        assert not page.car_yolo_toggle.isChecked()
        assert page.runtime.latest.read().uav.state == 'disconnect'

        cloud_events = []
        cam_events = []
        yolo_events = []
        page.vehicle_cloud_toggled.connect(cloud_events.append)
        page.camera_stream_requested.connect(lambda cam, en: cam_events.append((cam, en)))
        page.yolo_detection_requested.connect(lambda cam, en: yolo_events.append((cam, en)))

        page.car_cloud_check.setChecked(False)
        assert not page.car_cloud_button.isChecked()
        assert '已关' in page.car_cloud_button.text()
        page.car_cloud_button.setChecked(True)
        assert page.car_cloud_check.isChecked()
        assert cloud_events == [False, True]

        page.car_yolo_toggle.setChecked(True)
        assert page.car_cam_toggle.isChecked()
        assert cam_events == [('cam1', True)]
        assert yolo_events == [('cam1', True)]

        # Role visibility filter & IP quick switch
        page.role_checks[VEHICLE_ONLY].setChecked(False)
        assert VEHICLE_ONLY not in page.map_view.state.visible_roles
        page.role_checks[VEHICLE_ONLY].setChecked(True)
        assert VEHICLE_ONLY in page.map_view.state.visible_roles

        initial_ip = page.host.text()
        page._toggle_uav_ip()
        assert page.host.text() != initial_ip
    finally:
        page.close()
        app.processEvents()


def test_manual_buttons_forward_force_option_and_zero_offsets(tmp_path):
    app = QApplication.instance() or QApplication([])
    page = AirGroundPage(tmp_path)
    try:
        with patch.object(page.runtime, 'command') as command:
            page.coarse_lock.click()
            page.force_lock.setChecked(True)
            offsets = (1.2, -.7, .2, 12.)
            for spin, offset in zip(page.adjust, offsets):
                spin.setValue(offset)
            page.apply_adjustment.click()
            assert [spin.value() for spin in page.adjust] == [0.] * 4
            page.apply_adjustment.click()
            assert command.call_args_list == [
                call('coarse', False), call('adjust', (offsets, True)),
                call('adjust', ((0., 0., 0., 0.), True)),
            ]
    finally:
        page.close()
        app.processEvents()


def test_alignment_progress_stages_bar_and_hud_rendering(tmp_path):
    from calibration_system.air_ground.uav_client import SensorFrame, UavSnapshot

    app = QApplication.instance() or QApplication([])
    page = AirGroundPage(tmp_path)
    try:
        page.resize(1280, 720)
        page.show()
        app.processEvents()
        assert abs(page.threshold.maximum() - .80) < 1e-6

        rt = FusionRuntime(VehicleObservationCollector(tmp_path))
        t0 = 100.0
        rt._connect_started = t0

        # Stage 0: Vehicle reference building while disconnected
        s0 = rt._build_progress(t0, UavSnapshot(state='disconnect'))
        assert s0.active and s0.step_index == 0 and s0.percent == 0

        # Stage 1..5 progression while connecting and aligning UAV
        s1 = rt._build_progress(t0 + .8, UavSnapshot(state='connecting'))
        assert s1.active and s1.step_index == 1 and 8 <= s1.percent < 24

        s2 = rt._build_progress(t0 + 1.5, UavSnapshot(state='connected', rtt_ms=3.2))
        assert s2.active and s2.step_index == 2 and 24 <= s2.percent <= 40

        cloud = SensorFrame(t0 + 2.0, t0 + 2.0, np.zeros((120, 4), np.float32), {}, int((t0 + 2.0) * 1e9), True)
        s3 = rt._build_progress(t0 + 2.1, UavSnapshot(state='connected', cloud=cloud))
        assert s3.active and s3.step_index == 3 and 42 <= s3.percent <= 58

        rt.registration.submap.frames.append((np.eye(4), np.zeros((20, 3), np.float32)))
        s4 = rt._build_progress(t0 + 2.4, UavSnapshot(state='connected', cloud=cloud))
        assert s4.active and s4.step_index == 4 and 60 <= s4.percent < 78

        rt.registration.reference.tree = object()
        rt.registration.submap.frames.append((np.eye(4), np.zeros((20, 3), np.float32)))
        rt.registration.search_attempts = 2
        s5 = rt._build_progress(t0 + 2.8, UavSnapshot(state='connected', cloud=cloud))
        assert s5.active and s5.step_index == 5 and 78 <= s5.percent <= 95

        from dataclasses import replace
        snap5 = replace(rt.latest.read(), uav=UavSnapshot(state='connected', cloud=cloud),
                        registration_state='SEARCHING', progress=s5)
        page.present(snap5)
        app.processEvents()
        assert page.align_bar.isVisible() and page.align_bar.value() == s5.percent
        assert '5/6' in page.align_bar.format()
        assert not page.map_view.grab().isNull()

        # Stage 6: Locked -> 100% emerald HUD active initially, then auto-fades after > 2.4s
        rt.registration.latest_pose, rt.registration.last_valid = np.eye(4), t0 + 3.0
        rt.registration.reseed(np.eye(4), force=True)
        rt.registration.tick(t0 + 3.1)
        s6 = rt._build_progress(t0 + 3.1, UavSnapshot(state='connected', cloud=cloud))
        assert s6.active and s6.step_index == 6 and s6.percent == 100 and s6.tone == 'locked'
        snap6 = replace(snap5, registration_state='LOCKED', alignment=rt.registration.alignment, progress=s6)
        page.present(snap6)
        assert page.align_bar.isVisible() and page.align_bar.value() == 100
        assert '已对齐' in page.align_bar.format()
        assert not page.map_view.grab().isNull()

        s6_faded = rt._build_progress(t0 + 6.0, UavSnapshot(state='connected', cloud=cloud))
        assert not s6_faded.active and s6_faded.percent == 100
        rt.close()
    finally:
        page.close()
        app.processEvents()
