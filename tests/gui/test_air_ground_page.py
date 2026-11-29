"""Exercise the main window with a complete independently encoded dual-end replay."""

import json
import os
from pathlib import Path
import runpy
from types import SimpleNamespace
import time
from unittest.mock import patch

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')

import cv2
import lz4.frame
import numpy as np
from PyQt5.QtTest import QTest
from PyQt5.QtWidgets import QApplication

from calibration_system.air_ground.object_fusion import CO_OBSERVED, UAV_BLIND_SPOT, VEHICLE_ONLY
from calibration_system.air_ground.recorder import SessionRecorder
from calibration_system.air_ground.uav_client import CAMERA_INFO, LENGTH, POINTS, RGB, STATUS
from calibration_system.air_ground.voxel_map import UAV_BLIND_SPOT as BLIND_VOXEL
from calibration_system.integrated_calibration.page import IntegratedCalibrationPage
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
            page.drawer_button.click()
            window.sidebar_toggle_button.click()
            app.processEvents()
            assert window.pages.currentWidget().horizontalScrollBar().maximum() == 0
            with patch('calibration_system.xsim_pointpillars.gui_runtime.driver_port_in_use', return_value=True), \
                    patch.object(window.lidar_page, 'start') as at128_start:
                page.vehicle_requested.emit('AT128')
                at128_start.assert_not_called()
            end = time.monotonic() + 5.15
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
