import os
import threading
import unittest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PyQt5.QtCore import QPoint
from PyQt5.QtWidgets import QApplication

from calibration_system.core.theme import apply_theme
from calibration_system.ui.components import SharedLogPanel
from calibration_system.ui.shared_logging import LogLevel, LogSource, SharedLogBus


class SharedLogPanelTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])
        apply_theme(cls.app)

    def setUp(self):
        self.bus = SharedLogBus()
        self.panel = SharedLogPanel(self.bus)
        self.panel.resize(1000, self.panel.height())
        self.panel.show()
        self.app.processEvents()

    def tearDown(self):
        self.panel.close()
        self.panel.deleteLater()
        self.bus.deleteLater()
        self.app.processEvents()

    def assert_empty(self):
        self.assertEqual(self.bus.snapshot(), ())
        self.assertEqual(self.panel.view.toPlainText(), "")
        self.assertEqual(self.panel.count_label.text(), "0 条")

    def test_expanded_button_clears_system_and_other_sources(self):
        self.panel.set_collapsed(False)
        self.bus.append("发现 0 台相机")
        self.bus.append("未检测到 ARS548，已跳过毫米波驱动启动")
        self.bus.append("camera event", LogSource.CAMERA)
        self.bus.append("unknown event", LogSource.UNKNOWN)
        self.assertEqual(self.panel.count_label.text(), "4 条")

        # Regress the real clicked(bool) signal, not just a direct clear call.
        self.panel.clear_button.click()
        self.app.processEvents()
        self.assert_empty()

    def test_clear_remains_accessible_when_log_is_collapsed(self):
        self.assertTrue(self.panel._collapsed)
        self.assertTrue(self.panel.clear_button.isVisible())
        self.assertFalse(self.panel.view.isVisible())
        self.bus.append("collapsed event")
        self.panel.clear_button.click()
        self.assert_empty()

        self.panel.set_collapsed(False)
        self.panel.set_collapsed(True)
        self.assertTrue(self.panel.clear_button.isVisible())
        self.panel.clear_button.click()  # Clearing an empty history is safe.
        self.assert_empty()

    def test_clear_is_global_even_when_view_has_source_and_level_filters(self):
        self.panel.set_collapsed(False)
        self.bus.append("system event")
        self.bus.append("camera info", LogSource.CAMERA)
        self.bus.append("camera error", LogSource.CAMERA, LogLevel.ERROR)
        self.bus.append("radar error", LogSource.RADAR, LogLevel.ERROR)
        self.panel.source_filter.setCurrentIndex(
            self.panel.source_filter.findData(LogSource.CAMERA.value))
        self.panel.level_filter.setCurrentIndex(
            self.panel.level_filter.findData(LogLevel.ERROR.name))
        self.assertEqual(self.panel.count_label.text(), "1 条")

        self.panel.clear_button.click()
        self.assert_empty()
        self.panel.source_filter.setCurrentIndex(0)
        self.panel.level_filter.setCurrentIndex(0)
        self.assert_empty()

    def test_new_worker_logs_continue_after_clear(self):
        self.bus.append("old event")
        self.panel.clear_button.click()
        self.assert_empty()

        worker = threading.Thread(
            target=lambda: self.bus.append("new worker event", LogSource.LIDAR))
        worker.start()
        worker.join()
        self.app.processEvents()
        self.assertEqual(self.bus.count, 1)
        self.assertEqual(self.panel.count_label.text(), "1 条")
        self.assertIn("new worker event", self.panel.view.toPlainText())
        self.assertNotIn("old event", self.panel.view.toPlainText())
        self.panel.set_collapsed(False)
        self.assertIn("new worker event", self.panel.view.toPlainText())

    def test_filters_wrap_without_forcing_small_window_to_grow(self):
        self.panel.set_collapsed(False)
        for width in (1000, 540, 1000, 540):
            self.panel.resize(width, 156)
            for _ in range(4):
                self.app.processEvents()
            self.assertEqual(self.panel.width(), width)
            self.assertEqual(self.panel._filters_wrapped, width < 760)
            for control in (self.panel.source_filter,
                            self.panel.level_filter, self.panel.follow_check,
                            self.panel.copy_button, self.panel.export_button,
                            self.panel.clear_button, self.panel.toggle_button):
                position = control.mapTo(self.panel, QPoint())
                self.assertGreaterEqual(position.x(), 0)
                self.assertLessEqual(position.x() + control.width(), width)
                self.assertLessEqual(position.y() + control.height(), 156)
            self.assertGreater(self.panel.view.height(), 40)


if __name__ == "__main__":
    unittest.main()
