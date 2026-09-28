"""Offline layout regressions for the FAST-Calib workflow and helper windows."""

import os
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PyQt5.QtCore import QPoint
from PyQt5.QtWidgets import QApplication, QFrame, QWidget

from calibration_system.core.theme import apply_theme
from calibration_system.lidar.cam1_at128p_page import Cam1At128pCalibPage
from calibration_system.ui.main_window import JointCalibrationWindow, PAGE_CAM_LIDAR
from tools.cam1_at128p.choose_output_directory import DirectoryDialog
from tools.cam1_at128p.fast_calib_gui import FastCalibWindow


class FastCalibLayoutTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])
        apply_theme(cls.app)

    def flush(self):
        for _ in range(4):
            self.app.processEvents()

    def test_live_widgets_survive_responsive_stage_changes_without_starting_devices(self):
        with (patch.object(Cam1At128pCalibPage, "refresh_camera_devices"),
              patch.object(Cam1At128pCalibPage, "toggle_camera") as toggle_camera,
              patch.object(Cam1At128pCalibPage, "start_lidar_preview") as start_lidar):
            page = Cam1At128pCalibPage(initial_session=Path("/nonexistent/test-session"))
            try:
                page.resize(1180, 650)
                page.show()
                page.workflow_tabs.setCurrentIndex(1)
                self.flush()
                original_camera = page.camera_preview
                original_cloud = page.lidar_view
                for width, height in ((780, 530), (1180, 650), (780, 530)):
                    page.resize(width, height)
                    self.flush()
                    self.assertEqual(page.width(), width)
                    self.assertLess(page.minimumSizeHint().height(), 530)
                    self.assertIs(page.camera_preview, original_camera)
                    self.assertIs(page.lidar_view, original_cloud)
                    self.assertEqual(page.live_tabs.count(), 2 if width < 1120 else 0)
                    self.assertTrue(page.camera_live_panel.isVisible())
                    if width >= 1120:
                        self.assertTrue(page.lidar_live_panel.isVisible())
                    point = page.preview_button.mapTo(page, QPoint(0, 0))
                    self.assertGreaterEqual(point.y(), 0)
                    self.assertLessEqual(point.y() + page.preview_button.height(), page.height())
                for index in range(page.workflow_tabs.count()):
                    page.workflow_tabs.setCurrentIndex(index)
                    self.flush()
                toggle_camera.assert_not_called()
                start_lidar.assert_not_called()
                self.assertEqual(page.operation_command("check")[1][-1], "--dry-run")
            finally:
                page.shutdown()
                page.close()
                page.deleteLater()
                self.flush()

    def test_hidden_stage_reparents_back_to_visible_splitter_and_outer_page_fits(self):
        args = SimpleNamespace(
            square_mm=50, radar_points=Path('/nonexistent/radar.csv'),
            radar_workspace=Path('/nonexistent/radar'), cam1_at128p_session=None,
            output_dir=None, intrinsics=None, serial=None, mvs_root=Path('/nonexistent/MVS'))
        with (patch('calibration_system.ui.main_window.load_sdk', side_effect=RuntimeError('test')),
              patch.object(JointCalibrationWindow, 'start_radar'),
              patch.object(Cam1At128pCalibPage, 'refresh_camera_devices')):
            window = JointCalibrationWindow(args)
            try:
                window.show()
                page = window.cam_lidar_page
                camera_panel, lidar_panel = page.camera_live_panel, page.lidar_live_panel
                for width, height in ((1920, 1080), (1000, 700), (1366, 768),
                                      (1000, 700), (1920, 1080)):
                    window.show_page(0)
                    page.workflow_tabs.setCurrentIndex(0)
                    window.resize(width, height)
                    self.flush()
                    window.show_page(PAGE_CAM_LIDAR)
                    page.workflow_tabs.setCurrentIndex(1)
                    self.flush()
                    self.assertIs(page.camera_live_panel, camera_panel)
                    self.assertIs(page.lidar_live_panel, lidar_panel)
                    if page._live_compact:
                        for index, panel in enumerate((camera_panel, lidar_panel)):
                            page.live_tabs.setCurrentIndex(index)
                            self.flush()
                            self.assertTrue(panel.isVisible())
                    else:
                        self.assertTrue(camera_panel.isVisible())
                        self.assertTrue(lidar_panel.isVisible())
                    outer_scroll = window.pages.widget(PAGE_CAM_LIDAR)
                    self.assertEqual(outer_scroll.verticalScrollBar().maximum(), 0)
                    self.assertEqual(outer_scroll.horizontalScrollBar().maximum(), 0)
            finally:
                window.close()
                window.deleteLater()
                self.flush()

    def test_standalone_solver_actions_fit_compact_window_and_keep_command(self):
        window = FastCalibWindow(Path("/nonexistent/test-session"))
        try:
            window.resize(620, 500)
            window.show()
            self.flush()
            self.assertEqual(window.width(), 620)
            for button in (window.roi_button, window.check_button,
                           window.run_button, window.stop_button, window.open_button):
                point = button.mapTo(window, QPoint(0, 0))
                self.assertLessEqual(point.x() + button.width(), window.width())
                self.assertLessEqual(point.y() + button.height(), window.height())
            self.assertEqual(window.command("check")[-1], "--dry-run")
            self.assertIn("--holdout", window.command("solve"))
        finally:
            window.close()
            window.deleteLater()
            self.flush()

    def test_directory_dialog_handles_long_paths_without_screen_growth(self):
        with patch("tools.cam1_at128p.choose_output_directory.mounted_volumes", return_value=[]):
            dialog = DirectoryDialog(Path("/nonexistent") / ("long-directory-" * 30), "采集目录")
        try:
            dialog.resize(520, 300)
            dialog.show()
            self.flush()
            self.assertEqual(dialog.width(), 520)
            self.assertEqual(dialog.path_edit.toolTip(), dialog.path_edit.text())
            dialog.path_edit.clear()
            dialog.validate_and_accept()
            self.assertIsNone(dialog.selected)
            self.assertIn("不能为空", dialog.error.text())
        finally:
            dialog.close()
            dialog.deleteLater()
            self.flush()

    def test_compact_status_row_preserves_full_details_without_growing(self):
        with patch.object(Cam1At128pCalibPage, "refresh_camera_devices"):
            page = Cam1At128pCalibPage(initial_session=Path("/nonexistent/test-session"))
        try:
            page.show()
            detail = "输入文件不存在：" + "/very-long-directory" * 30
            page._set_state("error", detail)
            for width in (1180, 600, 1180):
                page.resize(width, 530)
                self.flush()
                self.assertEqual(page.width(), width)
                hero = page.findChild(QFrame, "fastCalibHero")
                self.assertLessEqual(hero.height(), 42)
                self.assertEqual(page.state_label.toolTip(), detail)
                self.assertEqual(page.state_label.property("state"), "error")
                self.assertLessEqual(page.state_label.fontMetrics().horizontalAdvance(
                    page.state_label.text()), page.state_label.width())
                self.assertEqual(page.workflow_tabs.count(), 3)
        finally:
            page.shutdown()
            page.close()
            page.deleteLater()
            self.flush()

    def test_lidar_empty_states_are_concise_but_faults_remain_visible(self):
        with patch.object(Cam1At128pCalibPage, "refresh_camera_devices"):
            page = Cam1At128pCalibPage(initial_session=Path("/nonexistent/test-session"))
        try:
            self.assertTrue(page.lidar_status.isHidden())
            self.assertTrue(page.lidar_stats.isHidden())
            page.set_lidar_active(True)
            page.on_lidar_status("正在启动 AT128 采集，等待点云…")
            self.assertEqual(page.lidar_view.stream_state, "waiting")
            self.assertEqual(page.lidar_view.empty_state_text()[0], "正在等待点云")
            page.show_lidar_frame({"points": [], "valid": 0, "raw": 0, "rate": 5.0})
            self.assertEqual(page.lidar_view.stream_state, "online")
            self.assertEqual(page.lidar_view.empty_state_text()[0], "当前帧无有效点")
            self.assertFalse(page.lidar_stats.isHidden())
            message = "点云已中断：请检查激光雷达供电、网线和 UDP 端口"
            page.on_lidar_status(message)
            self.assertEqual(page.lidar_status.text(), "数据中断")
            self.assertEqual(page.lidar_status.toolTip(), message)
            self.assertEqual(page.lidar_status.property("state"), "warning")
            self.assertFalse(page.lidar_status.isHidden())
            self.assertTrue(page.lidar_stats.isHidden())
            message = "激光雷达采集已退出（代码 -1），请查看下方日志"
            page.on_lidar_status(message)
            self.assertEqual(page.lidar_status.toolTip(), message)
            self.assertEqual(page.lidar_status.property("state"), "error")
            self.assertEqual(page.lidar_view.stream_state, "error")
            page.set_lidar_active(False)
            page.on_lidar_status("激光雷达采集已停止")
            self.assertEqual(page.lidar_view.stream_state, "offline")
            self.assertTrue(page.lidar_status.isHidden())
        finally:
            page.shutdown()
            page.close()
            page.deleteLater()
            self.flush()

    def test_selected_camera_cannot_reopen_overview_handles_during_any_worker_phase(self):
        owner = QWidget()
        owner.camera = owner.secondary_camera = None
        serial = "DB2189853"
        owner.connected_camera_serials = Mock(return_value={serial})
        with patch.object(Cam1At128pCalibPage, "refresh_camera_devices"):
            page = Cam1At128pCalibPage(owner, initial_session=Path("/nonexistent/test-session"))
            self.flush()
        page.camera_combo.addItem("chosen camera", serial)
        sdk = Mock()
        try:
            for phase in ("active", "pending", "stopping"):
                worker = SimpleNamespace(active=phase == "active", selected={"serial": serial})
                owner.preview_workers = {serial: worker} if phase != "stopping" else {}
                owner._stopping_preview_workers = {serial: worker} if phase == "stopping" else {}
                with self.subTest(phase=phase), patch.object(page, "_ensure_camera_sdk", return_value=sdk) as ensure:
                    page.connect_camera()
                    ensure.assert_not_called()
                    sdk.MvCamera.assert_not_called()
                    sdk.MvCamera.return_value.MV_CC_OpenDevice.assert_not_called()
                    self.assertIsNone(page.camera)
                    self.assertIn(serial, page.state_label.toolTip())
                    self.assertIn("总览", page.state_label.toolTip())
                    self.assertIn("等待释放", page.state_label.toolTip())
            owner.connected_camera_serials.assert_called()
            # Existing main/secondary exclusions remain intact even if their
            # serial differs from the current preview selection.
            owner.connected_camera_serials.return_value = set()
            owner.preview_workers = owner._stopping_preview_workers = {}
            for active_field in ("camera", "secondary_camera"):
                setattr(owner, active_field, object())
                with patch.object(page, "_ensure_camera_sdk", return_value=sdk) as ensure:
                    page.connect_camera()
                    ensure.assert_not_called()
                setattr(owner, active_field, None)
        finally:
            page.shutdown()
            owner.close()
            owner.deleteLater()
            self.flush()

    def test_paired_capture_checks_selected_camera_before_creating_a_process(self):
        owner = QWidget()
        owner.camera = owner.secondary_camera = None
        owner.connected_camera_serials = Mock(return_value={"DB2189853"})
        with patch.object(Cam1At128pCalibPage, "refresh_camera_devices"):
            page = Cam1At128pCalibPage(owner, initial_session=Path("/nonexistent/test-session"))
            self.flush()
        page.camera_combo.addItem("selected camera", "DB2189853")
        try:
            for phase in ("active", "pending", "stopping"):
                worker = SimpleNamespace(active=phase == "active")
                owner.preview_workers = {"DB2189853": worker} if phase != "stopping" else {}
                owner._stopping_preview_workers = {"DB2189853": worker} if phase == "stopping" else {}
                with self.subTest(phase=phase), patch.object(page, "_preflight_tool", return_value=True), \
                        patch("calibration_system.lidar.cam1_at128p_page.QProcess") as process:
                    page.start_preview()
                    process.assert_not_called()
                    self.assertIsNone(page.preview_process)
                    self.assertIn("DB2189853", page.state_label.toolTip())
        finally:
            page.shutdown()
            owner.close()
            owner.deleteLater()
            self.flush()

    def test_successful_camera_refresh_publishes_a_snapshot_including_zero_devices(self):
        refresh = Cam1At128pCalibPage.refresh_camera_devices
        with patch.object(Cam1At128pCalibPage, "refresh_camera_devices"):
            page = Cam1At128pCalibPage(initial_session=Path("/nonexistent/test-session"))
            self.flush()
        observed = []
        page.devices_enumerated.connect(observed.append)
        camera = {"serial": "DB2189859", "model": "MV-CS023-10GC", "ip": "192.168.1.213"}
        try:
            with patch.object(page, "_ensure_camera_sdk", return_value=object()), \
                    patch("calibration_system.lidar.cam1_at128p_page.enumerate_cameras", return_value=[camera]):
                refresh(page)
            self.assertEqual(observed, [[camera]])
            self.assertIsNot(observed[0], page.camera_devices)
            with patch.object(page, "_ensure_camera_sdk", return_value=object()), \
                    patch("calibration_system.lidar.cam1_at128p_page.enumerate_cameras", return_value=[]):
                refresh(page)
            self.assertEqual(observed, [[camera], []])
            self.assertEqual(page.camera_combo.count(), 0)
            self.assertEqual(page.camera_status.text(), "发现 0 台相机")
            with patch.object(page, "_ensure_camera_sdk", side_effect=OSError("offline test")):
                refresh(page)
            self.assertEqual(observed, [[camera], []], "A failed enumeration is not a successful empty result")
            self.assertEqual(page.camera_status.text(), "SDK 不可用")
            self.assertIn("offline test", page.camera_status.toolTip())
        finally:
            page.shutdown()
            page.close()
            page.deleteLater()
            self.flush()


if __name__ == "__main__":
    unittest.main()
