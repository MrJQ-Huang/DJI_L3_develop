"""Small offline canvases retain readable, truthful empty-state labels."""
import os
import unittest
from unittest.mock import Mock

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

import numpy as np
from PyQt5.QtCore import QRectF
from PyQt5.QtGui import QImage, QPainter
from PyQt5.QtWidgets import QApplication

from calibration_system.lidar.view import PointCloudView


class PointCloudCanvasLayoutTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def draw_empty(self, width, height, source="LIVE", state="offline"):
        view = PointCloudView()
        view.setMinimumSize(0, 0)
        view.resize(width, height)
        view.set_source_label(source)
        view.set_stream_state(state)
        image = QImage(width, height, QImage.Format_ARGB32)
        actual = QPainter(image)
        painter = Mock(wraps=actual)
        try:
            view._draw_empty_state(painter)
            calls = [call.args for call in painter.drawText.call_args_list]
            return view, calls
        finally:
            actual.end()

    def test_empty_text_fits_compact_canvas_above_default_origin_labels(self):
        for width, height in ((540, 195), (280, 195), (740, 420)):
            with self.subTest(width=width, height=height):
                view, calls = self.draw_empty(width, height)
                self.assertEqual(len(calls), 2)
                origin = view.project(np.zeros((1, 3)))[0]
                origin_label = QRectF(origin[0] - 15, origin[1] - 15, 45, 30)
                for rect, _flags, text in calls:
                    self.assertGreaterEqual(rect.top(), 54)
                    self.assertLessEqual(rect.bottom(), height - 27)
                    self.assertGreaterEqual(rect.left(), 0)
                    self.assertLessEqual(rect.right(), width)
                    self.assertFalse(rect.intersects(origin_label))
                    self.assertTrue(text)
                view.deleteLater()

    def test_offline_radar_does_not_claim_driver_is_online(self):
        view, calls = self.draw_empty(540, 195, source="RADAR")
        text = " ".join(call[2] for call in calls)
        self.assertIn("等待毫米波点云", text)
        self.assertNotIn("驱动在线", text)
        view.deleteLater()

    def test_playback_empty_hint_describes_playback_not_live_capture(self):
        view, calls = self.draw_empty(540, 195, source="PLAYBACK")
        self.assertIn("启动回放", calls[1][2])
        view.deleteLater()


if __name__ == "__main__":
    unittest.main()
