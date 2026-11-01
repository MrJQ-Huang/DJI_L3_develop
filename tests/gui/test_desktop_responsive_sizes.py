"""Desktop-size and logical-DPI regression checks for the workbench shell.

The test uses Qt logical sizes.  Physical DPI scaling is intentionally left to
Qt; at 125/150/200% the same breakpoints therefore operate on the reduced
logical viewport instead of a hard-coded physical monitor size.
"""

import os
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PyQt5.QtWidgets import QApplication

from calibration_system.core.theme import apply_theme
from calibration_system.ui.main_window import JointCalibrationWindow


class DesktopResponsiveSizesTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])
        apply_theme(cls.app)

    def setUp(self):
        self.patches = [
            patch("calibration_system.ui.main_window.load_sdk",
                  side_effect=RuntimeError("offline test")),
            patch.object(JointCalibrationWindow, "start_radar"),
            patch("calibration_system.lidar.cam1_at128p_page.Cam1At128pCalibPage.refresh_camera_devices"),
        ]
        for item in self.patches:
            item.start()
        args = SimpleNamespace(
            square_mm=50,
            radar_points=Path("/nonexistent/radar.csv"),
            radar_workspace=Path("/nonexistent/radar"),
            cam1_at128p_session=None,
            output_dir=None,
            intrinsics=None,
            serial=None,
            mvs_root=Path("/nonexistent/MVS"),
        )
        self.window = JointCalibrationWindow(args)
        self.window.show()

    def tearDown(self):
        self.window.close()
        self.window.deleteLater()
        for _ in range(8):
            self.app.processEvents()
        for item in reversed(self.patches):
            item.stop()

    def settle(self):
        for _ in range(10):
            self.app.processEvents()

    def test_supported_desktop_sizes_keep_every_page_horizontal_scroll_free(self):
        for width, height in ((1280, 720), (1366, 768),
                              (1920, 1080), (3840, 2160)):
            with self.subTest(width=width, height=height):
                self.window.resize(width, height)
                for page in range(5):
                    self.window.show_page(page)
                    self.settle()
                    scroll = self.window.pages.widget(page)
                    self.assertEqual(scroll.horizontalScrollBar().maximum(), 0)
                    self.assertEqual((self.window.width(), self.window.height()),
                                     (width, height))

    def test_chrome_density_reclaims_space_before_page_overflow(self):
        self.window.resize(1280, 720)
        self.settle()
        self.assertEqual(self.window.sidebar.width(), 188)
        self.assertEqual(self.window.camera_chip.minimumWidth(), 104)
        self.assertTrue(self.window.system_status.isVisible())

        self.window.resize(800, 600)
        self.settle()
        self.assertEqual(self.window.sidebar.width(), 64)
        self.assertEqual(self.window.camera_chip.minimumWidth(), 92)
        self.assertTrue(self.window.system_status.isVisible())

        self.window.resize(680, 560)
        self.settle()
        self.assertEqual(self.window.sidebar.width(), 64)
        self.assertFalse(self.window.system_status.isVisible())
        self.assertEqual(self.window.pages.widget(0).horizontalScrollBar().maximum(), 0)


if __name__ == "__main__":
    unittest.main()
