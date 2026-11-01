"""Offline layout checks; no ROS nodes or sensor processes are started."""
import os
import unittest
from unittest.mock import patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PyQt5.QtCore import Qt
from PyQt5.QtWidgets import QApplication, QLabel, QScrollArea, QWidget

from calibration_system.core.theme import apply_theme
from calibration_system.lidar.page import LidarPage
from calibration_system.ui.shared_logging import LogLevel, LogSource, SharedLogBus


class LidarWorkbenchLayoutTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])
        apply_theme(cls.app)

    def setUp(self):
        self.bus = SharedLogBus()
        self.page = LidarPage(log_bus=self.bus)

    def tearDown(self):
        self.page.shutdown()
        self.page.close()
        self.page.deleteLater()
        self.app.processEvents()

    def settle(self, width, height):
        self.page.resize(width, height)
        self.page.show()
        for _ in range(5):
            self.app.processEvents()

    def test_wide_layout_prioritizes_canvas_and_has_four_inspector_tabs(self):
        self.settle(1100, 560)
        self.assertEqual(self.page.workspace.orientation(), Qt.Horizontal)
        self.assertEqual(self.page.inspector.count(), 4)
        self.assertTrue(self.page.inspector.isVisible())
        self.assertGreater(self.page.view.width(), self.page.inspector.width())
        self.assertGreaterEqual(self.page.view.height(), 200)
        self.assertLess(self.page.minimumSizeHint().height(), 560)
        self.assertTrue(self.page.start_button.isVisible())
        self.assertTrue(self.page.stop_button.isVisible())

    def test_compact_layout_keeps_controls_and_offers_optional_inspector(self):
        self.settle(800, 500)
        self.assertEqual(self.page.workspace.orientation(), Qt.Vertical)
        self.assertFalse(self.page.inspector.isVisible())
        self.assertGreater(self.page.view.width(), 700)
        self.page.inspector_toggle.click()
        self.app.processEvents()
        self.assertTrue(self.page.inspector.isVisible())
        self.assertFalse(self.page.view_panel.isVisible())
        self.assertGreater(self.page.inspector.height(), 300)
        self.assertTrue(self.page.start_button.isVisible())
        self.assertLessEqual(self.page.width(), 800)
        self.assertLessEqual(self.page.height(), 500)
        self.page.inspector_toggle.click()
        self.app.processEvents()
        self.assertTrue(self.page.view_panel.isVisible())

    def test_resize_preserves_user_inspector_choice_and_does_not_start_device(self):
        with patch.object(self.page.controller, "start") as start:
            self.settle(1100, 560)
            self.page.inspector.setCurrentIndex(2)
            self.page.inspector_toggle.click()
            for width in (1200, 800, 1100):
                self.settle(width, 560)
                self.assertFalse(self.page.inspector.isVisible())
                self.assertFalse(self.page.inspector_toggle.isChecked())
                self.assertTrue(self.page.view_panel.isVisible())
                self.assertEqual(self.page.inspector.currentIndex(), 2)
            self.page.inspector_toggle.click()
            for width in (800, 1200, 800):
                self.settle(width, 560)
                self.assertTrue(self.page.inspector.isVisible())
                self.assertTrue(self.page.inspector_toggle.isChecked())
                self.assertEqual(self.page.view_panel.isVisible(), width >= 900)
                self.assertEqual(self.page.inspector.currentIndex(), 2)
            start.assert_not_called()

    def test_idle_status_is_neutral_and_kept_out_of_canvas_toolbar(self):
        self.settle(1100, 560)
        toolbar = self.page.findChild(QWidget, "workbenchToolbar")
        self.assertNotIn(self.page.state, toolbar.findChildren(QLabel))
        self.assertNotIn(self.page.state_dot, toolbar.findChildren(QLabel))
        self.assertTrue(self.page.telemetry_panel.isAncestorOf(self.page.state))
        self.assertTrue(self.page.state.isVisible())
        self.assertEqual(self.page.state.text(), "未启动")
        self.assertEqual(self.page.state.property("state"), "offline")
        self.assertEqual(self.page.state.property("tone"), "neutral")
        self.assertEqual(self.page.state_dot.property("tone"), "neutral")
        self.assertEqual(self.page.info_values["stale"].property("state"), "neutral")

    def test_fault_details_remain_visible_and_error_colored(self):
        self.settle(1100, 560)
        for message in (
                "设备 IP 无效：invalid",
                "激光雷达采集已退出（代码 -1），请查看下方日志"):
            with self.subTest(message=message):
                self.page._on_controller_status(message)
                self.assertTrue(self.page.state.isVisible())
                self.assertEqual(self.page.state.text(), message)
                self.assertEqual(self.page.state.toolTip(), message)
                self.assertEqual(self.page.state.property("tone"), "error")
                self.assertEqual(self.page.state_dot.property("tone"), "error")
                self.assertEqual(self.page.info_values["stale"].property("state"), "bad")
        self.page._on_controller_status("激光雷达采集已停止")
        self.assertEqual(self.page.state.text(), "已停止")
        self.assertEqual(self.page.state.property("tone"), "neutral")

    def test_monitor_retains_online_and_interrupted_status(self):
        self.settle(1100, 560)
        self.page.set_active(True)
        self.assertEqual(self.page.state.property("state"), "waiting")
        self.assertEqual(self.page.state.property("tone"), "neutral")
        self.assertEqual(self.page.view.empty_state_text()[0], "正在等待点云")
        self.page._on_controller_status("激光雷达采集中")
        self.assertEqual(self.page.state.property("state"), "online")
        self.assertEqual(self.page.state.property("tone"), "online")
        self.assertEqual(self.page.info_values["stale"].text(), "实时")
        self.page._on_controller_status("点云已中断：请检查激光雷达供电、网线和 UDP 端口")
        self.assertIn("已中断", self.page.state.text())
        self.assertEqual(self.page.state.property("state"), "stale")
        self.assertEqual(self.page.state.property("tone"), "stale")
        self.assertEqual(self.page.info_values["stale"].property("state"), "warning")

    def test_controller_status_transitions_reach_shared_lidar_source_once(self):
        """Page state and the shared log must use the same LIDAR source."""
        self.bus.clear()
        message = "正在启动 AT128 采集，等待点云…"
        self.page._on_controller_status(message)
        self.page._on_controller_status(message)  # controller repeats per frame
        records = self.bus.snapshot(source=LogSource.LIDAR)
        self.assertEqual([record.message for record in records], [message])

        error = "激光雷达采集已退出（代码 -1），请查看下方日志"
        self.page._on_controller_status(error)
        records = self.bus.snapshot(source=LogSource.LIDAR)
        self.assertEqual([record.message for record in records], [message, error])

    def test_startup_self_check_is_visible_under_lidar_source(self):
        records = self.bus.snapshot(source=LogSource.LIDAR)
        self.assertTrue(any("LiDAR 启动自检" in record.message for record in records))
        self.assertTrue(any("当前未启动" in record.message for record in records))
        # Startup has not been attempted; the missing-file warning (if any)
        # is separate from the neutral "当前未启动" state line.
        self.assertEqual(records[-1].level, LogLevel.INFO)

    def test_received_empty_frame_is_online_not_missing_or_interrupted(self):
        self.settle(1100, 560)
        self.page.set_active(True)
        self.page.show_frame({"points": [], "valid": 0, "raw": 0, "rate": 5.0})
        self.assertEqual(self.page.state.property("state"), "online")
        self.assertEqual(self.page.view.stream_state, "online")
        self.assertEqual(self.page.view.empty_state_text()[0], "当前帧无有效点")
        self.page.show_frame({"points": [], "stale": True})
        self.assertEqual(self.page.view.empty_state_text()[0], "数据流已中断")
        self.page.set_active(False)
        self.page._on_controller_status("激光雷达采集已停止")
        self.assertEqual(self.page.view.stream_state, "offline")
        self.assertEqual(self.page.state.property("tone"), "neutral")

    def test_live_values_and_start_arguments_are_preserved(self):
        with patch.object(self.page.controller, "start") as start:
            self.page.start()
            start.assert_called_once_with(
                self.page.device_ip.text(), self.page.host_ip.text(),
                self.page.port.value(), self.page.source_port.value(),
                self.page.correction.text())
        self.page.show_frame({
            "points": [[1, 2, 3, 5]], "rate": 4.5, "valid": 100, "raw": 120})
        self.assertEqual(self.page.metric_values["rate"].text(), "4.5 Hz")
        self.assertEqual(self.page.metric_values["valid"].text(), "100")
        self.assertEqual(self.page.metric_values["preview"].text(), "1")
        self.assertEqual(self.page.state.property("state"), "online")
        self.page.show_frame({"points": [], "stale": True})
        self.assertEqual(self.page.metric_values["rate"].text(), "—")
        self.assertEqual(self.page.state.property("state"), "stale")

    def test_outer_scroll_container_fits_short_desktop_viewports(self):
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setWidget(self.page)
        scroll.show()
        try:
            for width, height in ((1100, 534), (895, 466)):
                with self.subTest(width=width, height=height):
                    scroll.resize(width, height)
                    for _ in range(10):
                        self.app.processEvents()
                    self.assertEqual(scroll.verticalScrollBar().maximum(), 0)
                    self.assertEqual(scroll.horizontalScrollBar().maximum(), 0)
                    self.assertGreaterEqual(self.page.view.height(), 220)
                    if width < 900:
                        self.page.inspector_toggle.setChecked(True)
                    for index in range(self.page.inspector.count()):
                        self.page.inspector.setCurrentIndex(index)
                        for _ in range(5):
                            self.app.processEvents()
                        self.assertEqual(scroll.verticalScrollBar().maximum(), 0)
                    if width < 900:
                        self.page.inspector_toggle.setChecked(False)
        finally:
            scroll.takeWidget()
            scroll.close()
            scroll.deleteLater()


if __name__ == "__main__":
    unittest.main()
