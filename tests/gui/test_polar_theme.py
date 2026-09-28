"""Offline palette and rendering checks for the frosted polar workbench."""
import os
import unittest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PyQt5.QtCore import QCoreApplication, QEvent
from PyQt5.QtGui import QColor, QImage, QPalette
from PyQt5.QtWidgets import QApplication, QFrame, QLineEdit, QPlainTextEdit, QPushButton

from calibration_system.core.theme import COLORS, apply_theme
from calibration_system.ui.components import StatusChip
from calibration_system.ui.overview_page import _CameraPreview


def _luminance(value):
    color = QColor(value)
    channels = (color.redF(), color.greenF(), color.blueF())
    linear = [channel / 12.92 if channel <= 0.04045 else
              ((channel + 0.055) / 1.055) ** 2.4 for channel in channels]
    return sum(channel * weight for channel, weight in
               zip(linear, (0.2126, 0.7152, 0.0722)))


def _contrast(foreground, background):
    light, dark = sorted((_luminance(foreground), _luminance(background)), reverse=True)
    return (light + 0.05) / (dark + 0.05)


class PolarThemeTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])
        apply_theme(cls.app)

    def setUp(self):
        self.widgets = []

    def tearDown(self):
        for widget in reversed(self.widgets):
            widget.close()
            widget.deleteLater()
            QCoreApplication.sendPostedEvents(widget, QEvent.DeferredDelete)
        self.widgets.clear()
        self.app.processEvents()

    def show(self, widget, width=320, height=120):
        self.widgets.append(widget)
        widget.resize(width, height)
        widget.show()
        self.app.processEvents()
        return widget

    def test_application_palette_has_light_surfaces_and_readable_text(self):
        palette = self.app.palette()
        for role in (QPalette.Window, QPalette.Base, QPalette.Button,
                     QPalette.AlternateBase, QPalette.ToolTipBase):
            with self.subTest(role=role):
                # The blue-grey workspace may be darker than the light cards.
                minimum = 0.72 if role == QPalette.Window else 0.8
                self.assertGreater(_luminance(palette.color(role)), minimum)
        for foreground, background in ((QPalette.WindowText, QPalette.Window),
                                       (QPalette.Text, QPalette.Base),
                                       (QPalette.ButtonText, QPalette.Button),
                                       (QPalette.HighlightedText, QPalette.Highlight)):
            with self.subTest(foreground=foreground):
                self.assertGreaterEqual(_contrast(palette.color(foreground),
                                                  palette.color(background)), 4.5)

    def test_text_and_status_colors_meet_normal_text_contrast(self):
        for foreground in ("text", "muted", "primary", "success", "warning", "error"):
            for background in ("background", "surface", "raised"):
                with self.subTest(foreground=foreground, background=background):
                    self.assertGreaterEqual(_contrast(COLORS[foreground], COLORS[background]), 4.5)
        self.assertEqual(QColor(COLORS["primary_text"]), QColor("white"))
        self.assertGreaterEqual(_contrast(COLORS["primary_text"], COLORS["primary"]), 4.5)
        self.assertGreaterEqual(_contrast(COLORS["canvas_text"], COLORS["canvas"]), 4.5)

    def test_actual_controls_use_light_surfaces_and_cobalt_primary_action(self):
        panel = QFrame()
        panel.setObjectName("surfacePanel")
        for widget in (panel, QLineEdit(), QPlainTextEdit()):
            self.show(widget)
            rendered = widget.grab().toImage()
            # Sample the content away from borders, carets and scrollbars.
            color = rendered.pixelColor(rendered.width() // 3, rendered.height() // 3)
            with self.subTest(widget=type(widget).__name__):
                self.assertGreater(_luminance(color), 0.8)

        button = QPushButton()
        button.setObjectName("primaryButton")
        self.show(button, 180, 48)
        color = button.grab().toImage().pixelColor(60, 24)
        self.assertGreater(color.blue() - color.red(), 80)
        self.assertGreater(color.blue() - color.green(), 50)
        self.assertEqual(button.palette().color(QPalette.ButtonText), QColor("white"))

    def test_workspace_background_is_blue_grey_and_has_a_visible_gradient(self):
        shell = QFrame()
        shell.setObjectName("appShell")
        self.show(shell, 360, 220)
        rendered = shell.grab().toImage()
        colors = [rendered.pixelColor(x, y)
                  for x, y in ((16, 16), (180, 110), (340, 200))]
        for color in colors:
            with self.subTest(color=color.name()):
                self.assertNotEqual(color, QColor("white"))
                self.assertGreater(color.blue(), color.red())
                self.assertGreater(_luminance(color), 0.65)
                self.assertGreaterEqual(_contrast(COLORS["text"], color), 4.5)
                self.assertGreaterEqual(_contrast(COLORS["muted"], color), 4.5)
        distance = max(sum(abs(getattr(first, channel)() - getattr(second, channel)())
                           for channel in ("red", "green", "blue"))
                       for first in colors for second in colors)
        self.assertGreater(distance, 8, "Workspace should have a perceptible soft gradient")

    def test_same_glass_card_reflects_its_backdrop_and_keeps_text_readable(self):
        backdrop = QFrame()
        backdrop.setObjectName("glassTestBackdrop")
        card = QFrame(backdrop)
        card.setObjectName("surfacePanel")
        card.setGeometry(24, 20, 260, 100)
        self.show(backdrop, 320, 140)
        colors = []
        for background in ("#D6E2F0", "#EDF3FA"):
            backdrop.setStyleSheet(
                f"QFrame#glassTestBackdrop {{ background: {background}; }}")
            self.app.processEvents()
            rendered = backdrop.grab().toImage()
            self.assertEqual(rendered.pixelColor(8, 8), QColor(background))
            # Keep the identical card and coordinates; only its parent changes.
            color = rendered.pixelColor(80, 60)
            colors.append(color)
            self.assertNotEqual(color, QColor(background), "Card needs its own glass tint")
            for foreground in ("text", "muted", "primary"):
                self.assertGreaterEqual(_contrast(COLORS[foreground], color), 4.5)
        distance = sum(abs(getattr(colors[0], channel)() - getattr(colors[1], channel)())
                       for channel in ("red", "green", "blue"))
        self.assertGreater(distance, 3, "Glass should reveal the background, not paint opaque white")

    def test_overview_empty_preview_is_light(self):
        preview = self.show(_CameraPreview())
        rendered = preview.grab().toImage()
        # The message is centered, so inspect an unobstructed background point.
        self.assertGreater(_luminance(rendered.pixelColor(16, 16)), 0.8)

    def test_sensor_indicator_repaints_after_each_real_state_transition(self):
        chip = self.show(StatusChip("LiDAR"), 160, 48)
        for state, color in (("online", "success"), ("warning", "warning"),
                             ("error", "error"), ("neutral", "muted"),
                             ("offline", "error"), ("online", "success")):
            chip.set_state(state, state)
            self.app.processEvents()
            rendered = chip.dot.grab().toImage()
            center = rendered.pixelColor(rendered.width() // 2, rendered.height() // 2)
            with self.subTest(state=state):
                self.assertEqual(center, QColor(COLORS[color]))

    def test_camera_image_keeps_its_real_colors_and_aspect_ratio(self):
        preview = self.show(_CameraPreview(), 320, 160)
        frame = QImage(80, 80, QImage.Format_RGB32)
        frame.fill(QColor(235, 18, 42))
        preview.set_image(frame)
        self.app.processEvents()
        rendered = preview.grab().toImage()
        # The square frame remains centered without being stretched or tinted.
        center = rendered.pixelColor(rendered.width() // 2, rendered.height() // 2)
        self.assertEqual(center, QColor(235, 18, 42))
        self.assertGreater(_luminance(rendered.pixelColor(16, 16)), 0.8)
        self.assertEqual((preview.image.width(), preview.image.height()), (80, 80))


if __name__ == "__main__":
    unittest.main()
