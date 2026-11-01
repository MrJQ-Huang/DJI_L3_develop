"""Offline integration checks for the workbench shell and task layouts."""
import os
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PyQt5.QtCore import QPoint, Qt
from PyQt5.QtTest import QTest
from PyQt5.QtWidgets import QApplication, QMessageBox
from calibration_system.core.theme import apply_theme
from calibration_system.ui.main_window import JointCalibrationWindow
from calibration_system.ui.shared_logging import LogSource


class WorkbenchLayoutTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])
        apply_theme(cls.app)

    def setUp(self):
        self.patches = [
            patch("calibration_system.ui.main_window.load_sdk", side_effect=RuntimeError("offline test")),
            patch.object(JointCalibrationWindow, "start_radar"),
            patch("calibration_system.lidar.cam1_at128p_page.Cam1At128pCalibPage.refresh_camera_devices"),
        ]
        for item in self.patches:
            item.start()
        args = SimpleNamespace(square_mm=50, radar_points=Path("/nonexistent/radar.csv"),
                               radar_workspace=Path("/nonexistent/radar"), cam1_at128p_session=None,
                               output_dir=None, intrinsics=None, serial=None,
                               mvs_root=Path("/nonexistent/MVS"))
        self.window = JointCalibrationWindow(args)
        self.window.show()

    def flush(self):
        for _ in range(10):
            self.app.processEvents()

    def tearDown(self):
        self.window.close()
        self.window.deleteLater()
        self.flush()
        for item in reversed(self.patches):
            item.stop()

    def test_pages_fit_without_horizontal_scroll_and_camera_actions_remain_visible(self):
        window = self.window
        for width, height in ((1920, 1080), (1366, 768), (1000, 700)):
            window.resize(width, height)
            for index in range(5):
                window.show_page(index)
                self.flush()
                self.assertEqual((window.width(), window.height()), (width, height))
                scroll = window.pages.widget(index)
                self.assertEqual(scroll.horizontalScrollBar().maximum(), 0, (width, index))
                self.assertEqual(scroll.verticalScrollBar().maximum(), 0, (width, index))
            window.show_page(1)
            self.flush()
            viewport = window.pages.widget(1).viewport()
            for control in (window.connect_button, window.save_button, window.folder_button):
                position = control.mapTo(viewport, QPoint(0, 0))
                self.assertGreaterEqual(position.y(), 0)
                self.assertLessEqual(position.y() + control.height(), viewport.height())

    def test_dual_layout_reflows_after_hidden_page_resize_and_toggles(self):
        window = self.window
        window.resize(1366, 768)
        window.show_page(1)
        window.set_dual_layout(True)
        self.flush()
        window.show_page(2)
        window.resize(800, 700)
        self.flush()
        window.show_page(1)
        self.flush()
        for dual in (False, True, False, True):
            window.set_dual_layout(dual)
            self.flush()
            index = window.preview_grid.indexOf(window.secondary_video_panel)
            self.assertEqual(window.preview_grid.getItemPosition(index)[:2], (1, 0))
            self.assertEqual(window.preview_grid.columnStretch(1), 0)
            self.assertEqual(window.preview_grid.rowStretch(1), int(dual))
            self.assertGreater(window.video_label.width(), 600)

    def test_sidebar_button_reclaims_space_on_every_page_without_changing_window(self):
        window = self.window
        window.resize(1366, 768)
        self.flush()
        toggle = window.sidebar_toggle_button
        self.assertFalse(toggle.icon().isNull())
        radar_start_calls = window.start_radar.call_count
        for index in range(5):
            window.show_page(index)
            self.flush()
            scroll = window.pages.widget(index)
            expanded_width = scroll.viewport().width()
            self.assertEqual(window.sidebar.width(), 188)
            self.assertIn("收起", toggle.toolTip())
            self.assertTrue(toggle.isVisible())

            QTest.mouseClick(toggle, Qt.LeftButton)
            self.flush()
            self.assertEqual(window.sidebar.width(), 64)
            self.assertEqual(scroll.viewport().width(), expanded_width + 124)
            self.assertEqual(window.pages.currentIndex(), index)
            self.assertEqual((window.width(), window.height()), (1366, 768))
            self.assertEqual(scroll.horizontalScrollBar().maximum(), 0)
            self.assertIn("展开", toggle.toolTip())
            self.assertTrue(toggle.isVisible())
            self.assertFalse(toggle.icon().isNull())
            for button in window.page_buttons:
                self.assertEqual(button.text(), "")
                self.assertTrue(button.toolTip())
                self.assertFalse(button.icon().isNull())

            QTest.mouseClick(toggle, Qt.LeftButton)
            self.flush()
            self.assertEqual(window.sidebar.width(), 188)
            self.assertEqual(scroll.viewport().width(), expanded_width)
            self.assertEqual(window.pages.currentIndex(), index)
            self.assertEqual((window.width(), window.height()), (1366, 768))
            self.assertIn("收起", toggle.toolTip())
            self.assertTrue(all(button.text() for button in window.page_buttons))
        self.assertEqual(window.start_radar.call_count, radar_start_calls)

    def test_sidebar_manual_choice_overrides_automatic_compact_breakpoint(self):
        window = self.window
        for width, expected_sidebar in ((1366, 188), (1000, 188), (1366, 188), (1000, 188)):
            window.resize(width, 700)
            self.flush()
            self.assertEqual(window.sidebar.width(), expected_sidebar)

        # A narrow screen starts compact, but the operator can still expand it.
        window.resize(800, 700)
        self.flush()
        self.assertEqual(window.sidebar.width(), 64)
        QTest.mouseClick(window.sidebar_toggle_button, Qt.LeftButton)
        self.flush()
        self.assertEqual(window.sidebar.width(), 188)
        for width, page in ((1366, 1), (900, 2), (1000, 3), (1366, 4), (1000, 0)):
            window.resize(width, 700)
            window.show_page(page)
            self.flush()
            self.assertEqual(window.sidebar.width(), 188)
            self.assertEqual((window.width(), window.height()), (width, 700))
            self.assertTrue(window.sidebar_toggle_button.isVisible())

        QTest.mouseClick(window.sidebar_toggle_button, Qt.LeftButton)
        self.flush()
        for width, page in ((1366, 1), (900, 2), (1366, 0)):
            window.resize(width, 700)
            window.show_page(page)
            self.flush()
            self.assertEqual(window.sidebar.width(), 64)
            self.assertEqual((window.width(), window.height()), (width, 700))

    def test_sidebar_toggle_reflows_dual_preview_without_a_window_resize(self):
        window = self.window
        window.resize(900, 700)
        window.show_page(1)
        window.set_dual_layout(True)
        self.flush()
        self.assertEqual(window.sidebar.width(), 64)

        def assert_preview_position(position):
            index = window.preview_grid.indexOf(window.secondary_video_panel)
            self.assertEqual(window.preview_grid.getItemPosition(index)[:2], position)
            self.assertEqual((window.width(), window.height()), (900, 700))
            self.assertEqual(window.pages.currentIndex(), 1)
            self.assertEqual(window.pages.widget(1).horizontalScrollBar().maximum(), 0)

        assert_preview_position((0, 1))
        QTest.mouseClick(window.sidebar_toggle_button, Qt.LeftButton)
        self.flush()
        self.assertEqual(window.sidebar.width(), 188)
        assert_preview_position((1, 0))
        self.assertEqual(window.preview_grid.rowStretch(1), 1)
        self.assertEqual(window.preview_grid.columnStretch(1), 0)

        QTest.mouseClick(window.sidebar_toggle_button, Qt.LeftButton)
        self.flush()
        self.assertEqual(window.sidebar.width(), 64)
        assert_preview_position((0, 1))
        self.assertEqual(window.preview_grid.rowStretch(1), 0)
        self.assertEqual(window.preview_grid.columnStretch(1), 1)

    def test_all_six_overview_previews_fit_even_with_log_expanded(self):
        window = self.window
        for width, height in ((1920, 1080), (1366, 768), (1000, 700), (800, 600)):
            window.resize(width, height)
            window.show_page(0)
            for collapsed in (True, False):
                window.shared_log_panel.set_collapsed(collapsed)
                self.flush()
                scroll = window.pages.widget(0)
                viewport = scroll.viewport()
                self.assertEqual(scroll.horizontalScrollBar().maximum(), 0)
                self.assertEqual(scroll.verticalScrollBar().maximum(), 0)
                self.assertTrue(window.shared_log_panel.clear_button.isVisible())
                for slot in window.overview_page.camera_matrix.slots:
                    position = slot.preview.mapTo(viewport, QPoint(0, 0))
                    self.assertTrue(slot.preview.isVisible())
                    self.assertGreaterEqual(position.y(), 0)
                    self.assertLessEqual(position.y() + slot.preview.height(), viewport.height())
                    self.assertGreaterEqual(slot.preview.height(), 36)
        window.shared_log_panel.set_collapsed(True)

    def test_small_window_survives_sidebar_and_log_combinations_on_all_pages(self):
        window = self.window
        window.resize(800, 600)
        self.flush()
        for nav_collapsed in (True, False, True, False):
            if window._sidebar_collapsed != nav_collapsed:
                window.sidebar_toggle_button.click()
            for log_collapsed in (True, False):
                window.shared_log_panel.set_collapsed(log_collapsed)
                for index in range(5):
                    window.show_page(index)
                    self.flush()
                    with self.subTest(nav=nav_collapsed, log=log_collapsed, page=index):
                        self.assertEqual((window.width(), window.height()), (800, 600))
                        self.assertEqual(window.sidebar.width(), 64 if nav_collapsed else 188)
                        self.assertEqual(window.pages.widget(index).horizontalScrollBar().maximum(), 0)
                        for button in (window.shared_log_panel.clear_button,
                                       window.shared_log_panel.toggle_button):
                            pos = button.mapTo(window, QPoint())
                            self.assertLessEqual(pos.x() + button.width(), 800)

    def test_lidar_chip_follows_stream_state_not_process_activity(self):
        window = self.window
        lidar = window.lidar_page
        lidar.controller.active = True
        try:
            lidar.set_active(True)
            lidar._on_controller_status("正在启动 AT128 采集，等待点云…")
            self.assertEqual(window.lidar_chip.value.text(), "等待数据")
            self.assertEqual(window.lidar_chip.property("state"), "warning")
            lidar.show_frame({"points": [], "rate": 5.0, "raw": 0, "valid": 0})
            self.assertEqual(window.lidar_chip.value.text(), "在线")
            self.assertEqual(window.lidar_chip.property("state"), "online")
            lidar._on_controller_status("点云已中断：请检查激光雷达供电、网线和 UDP 端口")
            self.assertEqual(window.lidar_chip.value.text(), "数据中断")
            self.assertEqual(window.lidar_chip.property("state"), "warning")
            lidar._on_controller_status("激光雷达采集已退出（代码 -1），请查看下方日志")
            self.assertEqual(window.lidar_chip.property("state"), "error")
        finally:
            lidar.controller.active = False
            lidar.set_active(False)
            lidar._on_controller_status("激光雷达采集已停止")
        self.assertEqual(window.lidar_chip.value.text(), "未启动")
        self.assertEqual(window.lidar_chip.property("state"), "neutral")

    def test_lidar_status_signal_updates_global_and_lidar_log_sources(self):
        message = "点云已中断：请检查激光雷达供电、网线和 UDP 端口"
        self.window.lidar_page.controller.status.emit(message)
        self.flush()
        records = self.window.log_bus.snapshot()
        self.assertTrue(any(record.source == LogSource.LIDAR and
                            record.message == message for record in records))
        self.assertFalse(any(record.source == LogSource.SYSTEM and
                             record.message == message for record in records))

    def test_camera_and_radar_health_states_are_not_only_system_logs(self):
        self.window.log_bus.clear()
        self.window._last_sensor_log_statuses.clear()
        self.window.update_sensor_statuses()
        self.flush()
        records = self.window.log_bus.snapshot()
        self.assertTrue(any(record.source == LogSource.CAMERA and
                            "MVS SDK" in record.message for record in records))
        self.assertTrue(any(record.source == LogSource.RADAR and
                            "ARS548" in record.message for record in records))

    def test_sensor_statuses_are_mirrored_to_device_sources_without_duplicates(self):
        cases = (
            ("相机连接失败：MVS SDK 不可用", LogSource.CAMERA),
            ("毫米波驱动启动失败：Nebula 工作空间尚未构建", LogSource.RADAR),
            ("雷达显示启动失败：进程不可用", LogSource.RADAR),
            ("激光雷达采集中", LogSource.LIDAR),
            ("激光雷达采集已停止", LogSource.LIDAR),
            ("点云已中断：请检查激光雷达供电、网线和 UDP 端口", LogSource.LIDAR),
            ("FAST-Calib 点云：正在启动 AT128 采集，等待点云…", LogSource.LIDAR),
        )
        for message, source in cases:
            with self.subTest(source=source):
                self.window.set_status(message)
                self.window.set_status(message)
                records = [record for record in self.window.log_bus.snapshot(source=source)
                           if record.message == message]
                self.assertEqual(len(records), 1)
                self.assertEqual(sum(record.message == message
                                     for record in self.window.log_bus.snapshot()), 1)
                self.assertFalse(any(record.source == LogSource.SYSTEM and
                                     record.message == message
                                     for record in self.window.log_bus.snapshot()))

    def test_lidar_chip_distinguishes_calibration_preview_and_playback(self):
        window = self.window
        fast = window.cam_lidar_page
        fast.set_lidar_active(True)
        try:
            fast.on_lidar_status("正在启动 AT128 采集，等待点云…")
            self.assertEqual(window.lidar_chip.value.text(), "等待数据")
            fast.show_lidar_frame({"points": [], "raw": 0, "valid": 0})
            self.assertEqual(window.lidar_chip.value.text(), "标定预览")
            self.assertIn("FAST-Calib", window.lidar_chip.toolTip())
        finally:
            fast.set_lidar_active(False)
            fast.on_lidar_status("激光雷达采集已停止")
        lidar = window.lidar_page
        lidar.set_playback(True)
        try:
            self.assertEqual(window.lidar_chip.value.text(), "回放等待")
            lidar._set_link_state("online", "rosbag 回放中", "回放")
            self.assertEqual(window.lidar_chip.value.text(), "回放中")
            self.assertIn("PLAYBACK", window.lidar_chip.toolTip())
        finally:
            lidar.set_playback(False)
            lidar._playback_finished(0, 0)
        self.assertEqual(window.lidar_chip.value.text(), "未启动")

    def test_validation_failures_are_not_reported_as_system_ready(self):
        for message in ("设备 IP 无效：invalid", "本机 IP 无效：invalid",
                        "请指定此雷达对应的角度校正文件",
                        "驱动尚未编译，请运行 drivers/hesai_at128/scripts/build.sh"):
            self.window.set_status(message)
            self.assertEqual(self.window.system_status.property("state"), "error")
            self.assertEqual(self.window.system_status.text(), "异常")
        for message in ("发现 0 台相机", "激光雷达采集已停止", "已保存标定结果"):
            self.assertEqual(self.window._status_state(message), "neutral")

    def test_log_expansion_and_all_camera_tabs_keep_window_size(self):
        window = self.window
        window.resize(1000, 700)
        window.show_page(1)
        window.set_dual_layout(True)
        window.shared_log_panel.set_collapsed(False)
        for index in range(window.camera_tasks.count()):
            window.camera_tasks.setCurrentIndex(index)
            self.flush()
            self.assertEqual((window.width(), window.height()), (1000, 700))
            self.assertEqual(window.pages.widget(1).horizontalScrollBar().maximum(), 0)
        window.shared_log_panel.set_collapsed(True)

    def test_radar_nested_tabs_and_window_modes_remain_usable(self):
        window = self.window
        for size in ((1366, 768), (1000, 700)):
            window.resize(*size)
            window.show_page(2)
            for workspace in (0, 1):
                window.radar_page.workspace.setCurrentIndex(workspace)
                for inspector in range(window.radar_page.inspector.count()):
                    window.radar_page.inspector.setCurrentIndex(inspector)
                    self.flush()
                    scroll = window.pages.widget(2)
                    self.assertEqual(scroll.horizontalScrollBar().maximum(), 0)
                    self.assertEqual(scroll.verticalScrollBar().maximum(), 0)
        window.toggle_fullscreen()
        self.flush()
        self.assertTrue(window.isFullScreen())
        window.leave_fullscreen()
        self.flush()
        self.assertFalse(window.isFullScreen())
        self.assertTrue(window.isMaximized())
        window.showNormal()

    def test_radar_destructive_actions_show_values_and_respect_cancel(self):
        window = self.window
        record = dict(point_id="P01", role="标定", reference_frame="calibration_frame",
                      reference_x_m=1., reference_y_m=2., reference_z_m=3.)
        window.radar_records = [record.copy()]
        window.refresh_radar_table()
        window.radar_page.table.selectRow(0)
        with (patch("calibration_system.ui.main_window.QMessageBox.question", return_value=QMessageBox.No) as question,
              patch.object(window, "rewrite_radar_points") as write):
            window.delete_radar_point()
            self.assertEqual(window.radar_records, [record])
            window.update_selected_radar_reference()
            self.assertEqual(window.radar_records, [record])
            self.assertIn("原值", question.call_args.args[2])
            self.assertIn("新值", question.call_args.args[2])
            write.assert_not_called()


if __name__ == "__main__":
    unittest.main()
