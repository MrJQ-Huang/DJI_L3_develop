import os
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

import numpy as np
from PyQt5.QtWidgets import QApplication

from calibration_system.core.theme import apply_theme
from calibration_system.ui.main_window import JointCalibrationWindow, PAGE_CAMERA


class CameraViewportTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])
        apply_theme(cls.app)

    def test_repeated_frames_do_not_resize_single_or_dual_viewports(self):
        args = SimpleNamespace(
            square_mm=50, radar_points=Path('/nonexistent/radar.csv'),
            radar_workspace=Path('/nonexistent/radar'), cam1_at128p_session=None,
            output_dir=None, intrinsics=None, serial=None, mvs_root=Path('/nonexistent/MVS'))
        with (patch('calibration_system.ui.main_window.load_sdk', side_effect=RuntimeError('test')),
                patch.object(JointCalibrationWindow, 'start_radar'),
                patch('calibration_system.lidar.cam1_at128p_page.Cam1At128pCalibPage.refresh_camera_devices')):
            window = JointCalibrationWindow(args)
            try:
                window.resize(1400, 950)
                window.show()
                window.show_page(PAGE_CAMERA)
                frame = np.zeros((240, 384, 3), dtype=np.uint8)
                for dual in (False, True, False):
                    window.set_dual_layout(dual)
                    for _ in range(5):
                        self.app.processEvents()
                    labels = [window.video_label]
                    if dual:
                        labels.append(window.secondary_video_label)
                    initial = [label.size() for label in labels]
                    for _ in range(40):
                        for label in labels:
                            window.display_frame(label, frame)
                        self.app.processEvents()
                    self.assertEqual([label.size() for label in labels], initial)
                    for label in labels:
                        self.assertGreaterEqual(label.height(), 120)
                        self.assertLessEqual(label.pixmap().width(), label.contentsRect().width())
                        self.assertLessEqual(label.pixmap().height(), label.contentsRect().height())
            finally:
                window.close()
                window.deleteLater()
                self.app.processEvents()


if __name__ == '__main__':
    unittest.main()
