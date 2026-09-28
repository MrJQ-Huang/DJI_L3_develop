"""Light plot chrome does not alter the measured point-cloud color mapping."""
import os
import unittest
from unittest.mock import Mock

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

import numpy as np
from PyQt5.QtCore import Qt
from PyQt5.QtGui import QColor, QImage, QPainter
from PyQt5.QtWidgets import QApplication

from calibration_system.core.theme import COLORS
from calibration_system.lidar.view import PointCloudView
from calibration_system.radar.view import _RangeTrend


class PolarPointCloudThemeTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def test_both_plot_backgrounds_use_shared_light_canvas(self):
        for view in (PointCloudView(), _RangeTrend()):
            with self.subTest(view=type(view).__name__):
                view.resize(640, 360)
                view.show()
                self.app.processEvents()
                image = view.grab().toImage()
                self.assertEqual(image.pixelColor(0, 0).name(),
                                 COLORS["canvas"].lower())
                view.close()
                view.deleteLater()

    def test_canvas_labels_have_readable_light_background_contrast(self):
        def luminance(value):
            channels = QColor(value).getRgbF()[:3]
            linear = [channel / 12.92 if channel <= 0.04045 else
                      ((channel + 0.055) / 1.055) ** 2.4
                      for channel in channels]
            return sum(channel * weight for channel, weight in
                       zip(linear, (0.2126, 0.7152, 0.0722)))

        background = luminance(COLORS["canvas"])
        for key in ("canvas_text", "canvas_title", "primary"):
            color = luminance(COLORS[key])
            contrast = (max(background, color) + 0.05) / (
                min(background, color) + 0.05)
            with self.subTest(token=key):
                self.assertGreaterEqual(contrast, 4.5)

    def test_uncolored_points_use_cobalt_not_pale_cyan(self):
        view = PointCloudView()
        painter = Mock()
        view._draw_points(painter, np.array([[10.0, 10.0]]),
                          np.array([np.nan]))
        pen = painter.setPen.call_args.args[0]
        self.assertEqual(pen.color().name(), COLORS["primary"].lower())
        painter.setPen.assert_called_once()
        self.assertEqual(painter.drawPoints.call_count, 1)
        view.deleteLater()

    def test_intensity_points_get_only_a_thin_neutral_outline(self):
        view = PointCloudView()
        painter = Mock()
        pixels = np.array([[10.0, 10.0], [20.0, 20.0], [30.0, 30.0]])
        view._draw_points(painter, pixels, np.array([np.nan, 10.0, 20.0]))
        pens = [call.args[0] for call in painter.setPen.call_args_list]
        outline = pens[0]
        self.assertEqual(outline.color().name(), COLORS["canvas_text"].lower())
        self.assertEqual(outline.widthF(), 3.0)
        self.assertEqual(outline.capStyle(), Qt.RoundCap)
        for pen in pens[1:]:
            self.assertEqual(pen.widthF(), 2.0)
        outline_points = painter.drawPoints.call_args_list[0].args[0]
        self.assertEqual(len(outline_points), len(pixels))
        for point, pixel in zip(outline_points, pixels):
            self.assertEqual((point.x(), point.y()), tuple(pixel))
        view.deleteLater()

    def test_intensity_hues_and_measurements_remain_unchanged(self):
        view = PointCloudView()
        pixels = np.array([[10.0, 10.0], [20.0, 20.0], [30.0, 30.0]])
        intensity = np.array([0.0, 50.0, 100.0])
        original = intensity.copy()
        image = QImage(40, 40, QImage.Format_ARGB32)
        actual = QPainter(image)
        painter = Mock(wraps=actual)
        try:
            view._draw_points(painter, pixels, intensity)
            # The first pass is only a neutral visibility outline; subsequent
            # pens must retain exactly the original measured-intensity colors.
            pens = [call.args[0] for call in painter.setPen.call_args_list[1:]]
            self.assertEqual(len(pens), 3)
            # The prior 32-bucket cyan/lime/amber map stays untouched.
            for pen, bucket in zip(pens, (0, 15, 31)):
                expected = QColor.fromHsvF(0.52 - 0.38 * bucket / 31.0,
                                          0.72, 1.0)
                self.assertEqual(pen.color(), expected)
            np.testing.assert_array_equal(intensity, original)
        finally:
            actual.end()
            view.deleteLater()


if __name__ == "__main__":
    unittest.main()
