"""311 Lab branding remains visible without expanding the desktop chrome."""

import os
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PyQt5.QtCore import QPoint, QSize
from PyQt5.QtWidgets import QApplication

from calibration_system.core.theme import apply_theme
from calibration_system.ui.icons import lab_brand_icon
from calibration_system.ui.main_window import JointCalibrationWindow


class LabBrandingShellTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])
        apply_theme(cls.app)

    def setUp(self):
        self.patches = [
            patch("calibration_system.ui.main_window.load_sdk",
                  side_effect=RuntimeError("offline test")),
            patch.object(JointCalibrationWindow, "start_radar"),
            patch("calibration_system.lidar.cam1_at128p_page."
                  "Cam1At128pCalibPage.refresh_camera_devices"),
        ]
        for item in self.patches:
            item.start()
        args = SimpleNamespace(
            square_mm=50, radar_points=Path("/nonexistent/radar.csv"),
            radar_workspace=Path("/nonexistent/radar"),
            cam1_at128p_session=None, output_dir=None, intrinsics=None,
            serial=None, mvs_root=Path("/nonexistent/MVS"),
        )
        self.window = JointCalibrationWindow(args)
        self.window.show()

    def settle(self):
        for _ in range(10):
            self.app.processEvents()

    def tearDown(self):
        self.window.close()
        self.window.deleteLater()
        self.settle()
        for item in reversed(self.patches):
            item.stop()

    def test_compact_mark_is_rendered_with_accessible_lab_identity(self):
        mark = self.window.top_brand_mark
        self.assertFalse(lab_brand_icon().pixmap(QSize(32, 32)).isNull())
        self.assertFalse(mark.pixmap().isNull())
        self.assertFalse(self.window.windowIcon().isNull())
        self.assertIn("311", mark.accessibleName())
        self.assertIn("汽车电子所", mark.toolTip())
        self.assertIn("311", self.window.top_subtitle.text())
        self.assertNotIn("311", self.window.sidebar_brand.text())
        self.assertNotIn("西电杭州研究院", self.window.sidebar_subtitle.text())

    def test_brand_does_not_displace_sensor_states_at_desktop_breakpoints(self):
        for width, height in ((1920, 1080), (1366, 768), (800, 600), (680, 560)):
            with self.subTest(width=width, height=height):
                self.window.resize(width, height)
                self.settle()
                self.assertEqual((self.window.width(), self.window.height()),
                                 (width, height))
                self.assertTrue(self.window.top_brand_mark.isVisible())
                for chip in (self.window.camera_chip, self.window.lidar_chip,
                             self.window.radar_chip):
                    self.assertTrue(chip.isVisible())
                    location = chip.mapTo(self.window, QPoint())
                    self.assertGreaterEqual(location.x(), 0)
                    self.assertLessEqual(location.x() + chip.width(), width)
                self.assertEqual(self.window.top_subtitle.isVisible(), width >= 720)

    def test_collapsing_navigation_keeps_header_identity_and_releases_width(self):
        self.window.resize(1366, 768)
        self.settle()
        old_width = self.window.pages.width()
        self.window.sidebar_toggle_button.click()
        self.settle()
        self.assertFalse(self.window.sidebar_brand.isVisible())
        self.assertFalse(self.window.sidebar_subtitle.isVisible())
        self.assertTrue(self.window.top_brand_mark.isVisible())
        self.assertEqual(self.window.pages.width(), old_width + 124)


if __name__ == "__main__":
    unittest.main()
