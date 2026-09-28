"""Offline layout regressions for the sensor overview and stereo task dialog."""

import os
import unittest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PyQt5.QtCore import QPoint, Qt
from PyQt5.QtTest import QTest
from PyQt5.QtWidgets import QApplication, QDoubleSpinBox, QWidget

from calibration_system.camera.stereo_dialog import StereoCalibrationDialog
from calibration_system.core.theme import apply_theme
from calibration_system.ui.overview_page import OverviewPage


class ResponsiveOverviewStereoTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])
        apply_theme(cls.app)

    def events(self):
        for _ in range(8):
            self.app.processEvents()

    def test_six_camera_wall_uses_whole_page_without_duplicate_sensor_cards(self):
        page = OverviewPage()
        try:
            page.show()
            for width in (1300, 900, 600):
                page.resize(width, 440)
                self.events()
                self.assertEqual(page.camera_matrix._columns, 3)
                self.assertEqual(page.width(), width)
                self.assertEqual(page.height(), 440)
                self.assertEqual(page.camera_matrix.geometry(), page.rect())
                self.assertIsNone(page.findChild(QWidget, "devicesHost"))
                self.assertIsNone(page.findChild(QWidget, "overviewHeader"))
                for index, slot in enumerate(page.camera_matrix.slots):
                    self.assertEqual(page.camera_matrix.grid.getItemPosition(index)[:2],
                                     (index // 3, index % 3))
                    self.assertLessEqual(slot.mapTo(page, slot.rect().bottomRight()).y(),
                                         page.height())
            requested = []
            page.page_requested.connect(requested.append)
            QTest.mouseDClick(page.camera_matrix.slots[4].preview, Qt.LeftButton)
            self.assertEqual(requested, [1])
            self.assertFalse(page.styleSheet(), "Overview must inherit the shared theme")
        finally:
            page._camera_refresh_timer.stop()
            page.close()
            page.deleteLater()
            self.events()

    def test_stereo_inputs_reflow_without_hiding_pinned_action(self):
        owner = QWidget()
        owner.square_spin = QDoubleSpinBox(owner)
        owner.square_spin.setValue(50)
        dialog = StereoCalibrationDialog(owner)
        try:
            dialog.resize(1040, 720)
            dialog.show()
            self.events()
            self.assertEqual(dialog._input_columns, 2)
            for width, height, columns in ((1040, 720, 2), (720, 520, 1), (520, 360, 1)):
                dialog.resize(width, height)
                self.events()
                self.assertEqual(dialog.width(), width)
                self.assertEqual(dialog.height(), height)
                self.assertEqual(dialog._input_columns, columns)
                self.assertEqual(dialog.scroll.horizontalScrollBar().maximum(), 0)
                position = dialog.run_button.mapTo(dialog, QPoint(0, 0))
                self.assertGreaterEqual(position.y(), 0)
                self.assertLessEqual(position.y() + dialog.run_button.height(), height)
                self.assertTrue(dialog.run_button.isVisible())
            self.assertGreater(dialog.scroll.verticalScrollBar().maximum(), 0)
            dialog.folders[0].setText("/very-long-path/" * 80)
            self.events()
            self.assertEqual(dialog.width(), 520)
            self.assertEqual(dialog.folders[0].toolTip(), dialog.folders[0].text())
        finally:
            dialog.close()
            dialog.deleteLater()
            owner.deleteLater()
            self.events()

    def test_missing_stereo_inputs_report_status_without_starting_a_process(self):
        owner = QWidget()
        owner.square_spin = QDoubleSpinBox(owner)
        dialog = StereoCalibrationDialog(owner)
        try:
            dialog.start()
            self.assertIn("输入未齐全", dialog.task_status.text())
            self.assertIsNone(dialog.process)
            self.assertTrue(dialog.run_button.isEnabled())
        finally:
            dialog.deleteLater()
            owner.deleteLater()
            self.events()


if __name__ == "__main__":
    unittest.main()
