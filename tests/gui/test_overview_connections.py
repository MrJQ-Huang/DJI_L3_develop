import os
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

import numpy as np
from PyQt5.QtWidgets import QApplication
from calibration_system.ui.main_window import JointCalibrationWindow


class OverviewConnectionsTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        args = SimpleNamespace(
            square_mm=50, radar_points=Path('/nonexistent/radar.csv'),
            radar_workspace=Path('/nonexistent/radar'), cam1_at128p_session=None,
            output_dir=None, intrinsics=None, serial=None, mvs_root=Path('/nonexistent/MVS'))
        for target, options in (
                ('calibration_system.ui.main_window.load_sdk', {'side_effect': RuntimeError('test')}),
                ('calibration_system.ui.main_window.JointCalibrationWindow.start_radar', {}),
                ('calibration_system.lidar.cam1_at128p_page.Cam1At128pCalibPage.refresh_camera_devices', {})):
            patcher = patch(target, **options)
            patcher.start()
            self.addCleanup(patcher.stop)
        self.window = JointCalibrationWindow(args)
        self.window.camera_combo.addItem('cam2', 'DB2189878')
        self.window.camera_combo.addItem('cam1', 'DB2189859')
        self.cam1 = {'serial': 'DB2189859', 'model': 'MV-CS023-10GC'}
        self.cam2 = {'serial': 'DB2189878', 'model': 'MV-CS023-10GC'}

    def tearDown(self):
        self.window.timer.stop()
        self.window.camera = self.window.secondary_camera = None
        self.window.cam_lidar_page.camera = None
        self.window.close()
        self.window.deleteLater()
        self.app.processEvents()

    def test_connect_targets_requested_serial(self):
        with patch.object(self.window, 'connect_camera') as connect:
            self.window.toggle_overview_camera('DB2189859')
            connect.assert_called_once()
            self.assertEqual(self.window.camera_combo.currentData(), 'DB2189859')

    def test_camera_chip_includes_fast_calib_owner_without_claiming_live_frames(self):
        self.window.sdk = Mock()
        self.window.cam_lidar_page.camera = Mock()
        self.window.cam_lidar_page.camera_selected = self.cam1
        self.window.update_sensor_statuses()
        self.assertEqual(self.window.camera_chip.value.text(), '已连接')
        self.assertIn('实时帧状态见六路预览', self.window.camera_chip.toolTip())
        self.assertEqual(self.window.overview_page.camera_matrix.summary.text(), '1 / 6 已连接')
        self.window.cam_lidar_page.camera = None
        self.window.update_sensor_statuses()
        self.assertEqual(self.window.camera_chip.value.text(), '未检测到')

    def test_fast_calib_enumeration_replaces_shared_snapshot_without_opening_cameras(self):
        self.window.sdk = Mock()
        first = dict(self.cam1, ip='192.168.1.213')
        second = dict(self.cam2, ip='192.168.1.214')
        with patch.object(self.window, 'connect_camera') as connect, \
                patch.object(self.window, 'enable_dual_preview') as dual:
            self.window.cam_lidar_page.devices_enumerated.emit([first, second, first])
            self.assertEqual(self.window.camera_combo.count(), 2)
            self.assertTrue(self.window.overview_page.camera_matrix.slots[0].connection_button.isEnabled())
            self.window.cam_lidar_page.devices_enumerated.emit([second])
            self.assertEqual(self.window.camera_combo.count(), 1)
            self.assertEqual(self.window.camera_combo.currentData(), self.cam2['serial'])
            self.assertEqual(self.window.overview_page.camera_matrix.slots[0].state.value.text(), '未检测到')
            self.window.cam_lidar_page.devices_enumerated.emit([])
            self.assertEqual(self.window.camera_combo.count(), 0)
            self.assertFalse(self.window.cameras)
            connect.assert_not_called()
            dual.assert_not_called()

    def test_failed_enumeration_drops_old_snapshot_and_preserves_open_owner(self):
        self.window.sdk = Mock()
        self.window.cameras = [self.cam1, self.cam2]
        self.window.camera = Mock()
        self.window.selected = self.cam1
        with patch('calibration_system.ui.main_window.enumerate_cameras',
                   side_effect=RuntimeError('test transport failure')):
            self.window.refresh_cameras()
        self.assertFalse(self.window.cameras)
        self.assertEqual(self.window.camera_combo.count(), 0)
        self.assertIn('test transport failure', self.window.camera_enumeration_error)
        slots = self.window.overview_page.camera_matrix.slots
        self.assertEqual(slots[0].connection_button.text(), '断开')
        self.assertTrue(slots[0].connection_button.isEnabled())
        self.assertEqual(slots[1].state.value.text(), '枚举失败')
        self.assertFalse(slots[1].connection_button.isEnabled())
        self.window.set_camera_devices([dict(self.cam2, ip='192.168.1.214')])
        self.assertFalse(self.window.camera_enumeration_error)
        self.assertEqual(slots[1].state.value.text(), '待连接')

    def test_global_enable_starts_missing_devices_and_can_cancel_queue(self):
        self.window.cameras = [self.cam2, self.cam1]
        self.window.camera = Mock()
        self.window.selected = self.cam1
        with patch.object(self.window, 'refresh_cameras'), \
                patch.object(self.window, 'start_radar') as radar, \
                patch.object(self.window.lidar_page, 'start') as lidar, \
                patch.object(self.window, 'toggle_overview_camera') as camera:
            self.window.overview_page.header.sensors_button.click()
            radar.assert_called_once()
            lidar.assert_called_once()
            self.assertEqual(list(self.window._sensor_start_queue), ['DB2189878'])
            self.assertEqual(self.window.overview_page.header.sensors_button.text(), '一键断开')
            with patch.object(self.window, 'disconnect_camera') as disconnect, \
                    patch.object(self.window, 'stop_radar') as stop_radar, \
                    patch.object(self.window.lidar_page.controller, 'stop') as stop_lidar:
                self.window.overview_page.header.sensors_button.click()
                disconnect.assert_called_once()
                stop_radar.assert_called_once()
                stop_lidar.assert_called_once()
            self.window._start_next_sensor_camera()
            camera.assert_not_called()
            self.assertFalse(self.window._sensor_start_timer.isActive())

    def test_global_enable_preserves_running_radar_and_lidar(self):
        self.window.cameras = [self.cam1]
        with patch.object(self.window, 'refresh_cameras'), \
                patch.object(self.window, '_radar_is_running', return_value=True), \
                patch.object(self.window, 'start_radar') as radar, \
                patch.object(self.window.lidar_page, 'start') as lidar, \
                patch.object(self.window, 'toggle_overview_camera') as camera:
            self.window.lidar_page.controller.active = True
            try:
                self.window.toggle_all_sensors()
                self.window._start_next_sensor_camera()
                camera.assert_called_once_with('DB2189859')
                radar.assert_not_called()
                lidar.assert_not_called()
            finally:
                self.window.lidar_page.controller.active = False

    def test_third_camera_keeps_cam03_slot_and_connects_by_serial(self):
        serial = 'DB2189768'
        self.window.sdk = Mock()
        self.window.cameras = [
            {'serial': serial, 'model': 'MV-CS023-10GC', 'ip': '192.168.1.212'},
            self.cam2,
            self.cam1,
        ]
        self.window.camera_combo.addItem('cam3', serial)
        self.window.overview_page._refresh_camera_slots()
        slot = self.window.overview_page.camera_matrix.slots[2]
        self.assertEqual(slot.serial, serial)
        self.assertIn('192.168.1.212', slot.preview.toolTip())
        self.assertTrue(slot.connection_button.isEnabled())
        with patch.object(self.window, 'connect_camera') as connect:
            slot.connection_button.click()
            connect.assert_called_once()
            self.assertEqual(self.window.camera_combo.currentData(), serial)

    def test_second_connection_targets_requested_serial_without_pair_capture(self):
        self.window.camera = Mock()
        self.window.selected = self.cam1
        with patch.object(self.window, 'enable_dual_preview') as connect:
            self.window.toggle_overview_camera('DB2189878')
            connect.assert_called_once_with(serial='DB2189878')
            self.assertFalse(self.window.pair_toggle.isChecked())

    def test_six_streams_keep_frames_bound_to_serial_and_disconnect_independently(self):
        self.window.sdk = Mock()
        self.window.camera, self.window.secondary_camera = Mock(), Mock()
        self.window.selected, self.window.secondary_selected = self.cam1, self.cam2
        extras = [
            {'serial': serial, 'model': 'MV-CS023-10GC', 'ip': f'192.168.1.{212 - index}',
             'subnet_mask': '255.255.255.0', 'host_interface_ip': '192.168.1.88',
             'device_info': object()}
            for index, serial in enumerate(('DB2189768', 'DB2189776', 'DB2189853', 'DB2189874'))
        ]
        self.window.cameras = list(reversed([self.cam1, self.cam2] + extras))
        workers = {}

        def make_worker(_sdk, selected, _parent):
            worker = Mock()
            worker.serial = selected['serial']
            worker.selected = selected
            worker.active = True
            workers[worker.serial] = worker
            return worker

        with patch('calibration_system.ui.main_window.PreviewCameraWorker', side_effect=make_worker):
            for entry in extras:
                self.window.toggle_overview_camera(entry['serial'])
        self.assertEqual(len(self.window.connected_camera_serials()), 6)
        self.window.overview_page._refresh_camera_slots()
        for index, serial in enumerate(('DB2189859', 'DB2189878') + tuple(e['serial'] for e in extras)):
            frame = np.zeros((12, 16, 3), dtype=np.uint8)
            frame[:, :, 2] = (index + 1) * 30
            if serial in workers:
                self.window._on_preview_frame(workers[serial], serial, frame)
            else:
                self.window.overview_page.set_camera_frame(serial, frame)
        self.window.overview_page._refresh_camera_slots()
        for index, slot in enumerate(self.window.overview_page.camera_matrix.slots):
            self.assertIn(slot.serial, slot.index_label.toolTip())
            self.assertEqual(slot.preview.image.pixelColor(1, 1).red(), (index + 1) * 30)
        self.window.start_preview_camera('SERIAL7')
        self.assertNotIn('SERIAL7', self.window.preview_workers)

        stopped = workers['DB2189853']
        self.window.toggle_overview_camera('DB2189853')
        stopped.request_stop.assert_called_once()
        self.window._on_preview_frame(stopped, 'DB2189853', np.zeros((12, 16, 3), dtype=np.uint8))
        self.assertNotIn('DB2189853', self.window.overview_page._frames)
        self.window._on_preview_finished(stopped)
        self.assertEqual(len(self.window.connected_camera_serials()), 5)
        self.assertIn('DB2189874', self.window.preview_workers)

    def test_disconnecting_primary_keeps_other_device_handle(self):
        first, second = Mock(), Mock()
        self.window.camera, self.window.secondary_camera = first, second
        self.window.selected, self.window.secondary_selected = self.cam1, self.cam2
        with patch.object(self.window, '_refresh_primary_camera_controls'):
            self.window.toggle_overview_camera('DB2189859')
        self.assertIs(self.window.camera, second)
        self.assertEqual(self.window.selected['serial'], 'DB2189878')
        first.MV_CC_CloseDevice.assert_called_once()
        second.MV_CC_CloseDevice.assert_not_called()
        second.MV_CC_DestroyHandle.assert_not_called()
        self.assertIsNone(self.window.secondary_camera)
        self.assertTrue(self.window.timer.isActive())

    def test_disconnecting_secondary_keeps_primary_handle(self):
        first, second = Mock(), Mock()
        self.window.camera, self.window.secondary_camera = first, second
        self.window.selected, self.window.secondary_selected = self.cam1, self.cam2
        self.window.toggle_overview_camera('DB2189878')
        self.assertIs(self.window.camera, first)
        first.MV_CC_CloseDevice.assert_not_called()
        second.MV_CC_CloseDevice.assert_called_once()

    def test_calibration_owned_camera_disconnects_through_its_owner(self):
        self.window.cam_lidar_page.camera = Mock()
        self.window.cam_lidar_page.camera_selected = self.cam1
        with patch.object(self.window.cam_lidar_page, 'disconnect_camera') as disconnect:
            self.window.toggle_overview_camera('DB2189859')
            disconnect.assert_called_once()


if __name__ == '__main__':
    unittest.main()
