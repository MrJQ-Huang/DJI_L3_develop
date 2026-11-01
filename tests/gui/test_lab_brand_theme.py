"""Lab identity tokens stay compatible with the glass workbench palette."""
import os
import unittest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PyQt5.QtGui import QColor, QPalette
from PyQt5.QtWidgets import QApplication, QLabel, QPushButton

from calibration_system.core.theme import (
    APP_STYLESHEET, BRAND, COLORS, SENSOR_BRAND, apply_theme, sensor_brand,
)


def contrast(first, second):
    def luminance(value):
        color = QColor(value)
        channels = (color.redF(), color.greenF(), color.blueF())
        linear = [x / 12.92 if x <= 0.04045 else ((x + 0.055) / 1.055) ** 2.4
                  for x in channels]
        return sum(a * b for a, b in zip(linear, (0.2126, 0.7152, 0.0722)))

    high, low = sorted((luminance(first), luminance(second)), reverse=True)
    return (high + 0.05) / (low + 0.05)


class LabBrandThemeTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])
        apply_theme(cls.app)

    def test_lab_identity_and_cobalt_compatibility_are_explicit(self):
        self.assertEqual(BRAND["mark"], "311")
        self.assertIn("汽车电子所", BRAND["lab_name"])
        self.assertEqual(BRAND["institution"], "西电杭州研究院")
        self.assertEqual(COLORS["primary"], COLORS["lab_cobalt"])
        self.assertNotIn("$", APP_STYLESHEET)

    def test_brand_text_retains_normal_text_contrast(self):
        # Cyan belongs to fine accents, never to body-copy text on ice/glass.
        for foreground in ("lab_navy", "lab_deep", "lab_muted"):
            for background in ("lab_ice", "surface", "background"):
                with self.subTest(foreground=foreground, background=background):
                    self.assertGreaterEqual(contrast(COLORS[foreground], COLORS[background]), 4.5)

    def test_sensor_tokens_are_normalised_and_cannot_be_mutated_by_a_page(self):
        lidar = sensor_brand(" LiDAR ")
        self.assertEqual(lidar["glyph"], "lidar")
        self.assertEqual(sensor_brand("pointcloud"), lidar)
        lidar["accent"] = "#000000"
        self.assertEqual(sensor_brand("LIDAR")["accent"], SENSOR_BRAND["lidar"]["accent"])
        self.assertEqual(sensor_brand(None)["label"], "SENSOR")

    def test_lab_labels_and_navigation_keep_semantic_readable_colors(self):
        label = QLabel("汽车电子所 · 311实验室")
        label.setObjectName("labName")
        label.ensurePolished()
        self.assertEqual(label.palette().color(QPalette.WindowText), QColor(COLORS["lab_navy"]))
        button = QPushButton("毫米波雷达")
        button.setObjectName("navButton")
        button.setCheckable(True)
        button.setChecked(True)
        button.resize(180, 44)
        button.show()
        self.app.processEvents()
        rendered = button.grab().toImage()
        pixels = {rendered.pixelColor(x, y).name()
                  for y in range(rendered.height()) for x in range(rendered.width())}
        # Font antialiasing need not contain an exact solid text-color pixel.
        accent = QColor(COLORS["accent"])
        self.assertTrue(any(max(abs(QColor(pixel).red() - accent.red()),
                                abs(QColor(pixel).green() - accent.green()),
                                abs(QColor(pixel).blue() - accent.blue())) <= 24
                            for pixel in pixels))
        self.assertIn(COLORS["lab_cyan"].lower(), pixels)
        button.close()
        label.deleteLater()
        button.deleteLater()


if __name__ == "__main__":
    unittest.main()
