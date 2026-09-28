import os
import unittest
from types import SimpleNamespace
from unittest.mock import patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

import numpy as np
from PyQt5.QtWidgets import QApplication, QWidget

from calibration_system.ui.overview_page import OverviewPage


class OverviewPreviewTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        self.owner = QWidget()
        self.owner.sdk = object()
        self.cam1 = dict(serial="DB2189859", model="MV-CS023-10GC", ip="192.168.1.213")
        self.cam2 = dict(serial="DB2189878", model="MV-CS023-10GC", ip="192.168.1.214")
        self.owner.cameras = [self.cam2, self.cam1, self.cam2]
        self.owner.camera = object()
        self.owner.selected = self.cam1
        self.owner.secondary_camera = object()
        self.owner.secondary_selected = self.cam2
        self.page = OverviewPage(self.owner, {"DB2189859": 1, "DB2189878": 2})
        self.page._camera_refresh_timer.stop()
        self.page._refresh_camera_slots()
        self.frame = np.zeros((120, 192, 3), dtype=np.uint8)
        self.frame[:, :, 2] = 255

    def tearDown(self):
        self.page.close()
        self.owner.close()
        self.page.deleteLater()
        self.owner.deleteLater()
        self.app.processEvents()

    def test_serial_mapping_survives_reversed_and_duplicate_enumeration(self):
        slots = self.page.camera_matrix.slots
        self.assertEqual([s.serial for s in slots[:2]], ["DB2189859", "DB2189878"])
        self.owner.cameras.reverse()
        self.page._refresh_camera_slots()
        self.assertEqual([s.serial for s in slots[:2]], ["DB2189859", "DB2189878"])
        self.assertEqual(self.page.camera_matrix.summary.text(), "2 / 6 已连接")

    def test_connection_buttons_emit_bound_serial_and_follow_device_state(self):
        requested = []
        self.page.camera_connection_requested.connect(requested.append)
        slots = self.page.camera_matrix.slots
        self.assertEqual(slots[0].connection_button.text(), "断开")
        slots[0].connection_button.click()
        self.assertEqual(requested, ["DB2189859"])
        self.owner.secondary_camera = None
        self.owner.secondary_selected = None
        self.page._refresh_camera_slots()
        self.assertEqual(slots[1].connection_button.text(), "连接")
        self.assertTrue(slots[1].connection_button.isEnabled())
        slots[1].connection_button.click()
        self.assertEqual(requested[-1], "DB2189878")
        self.assertFalse(slots[2].connection_button.isEnabled())

    def test_preview_owns_pixels_and_preserves_color_and_aspect_ratio(self):
        self.page.set_camera_frame("DB2189859", self.frame)
        self.frame[:] = 0
        self.page._refresh_camera_slots()
        image = self.page.camera_matrix.slots[0].preview.image
        self.assertFalse(image.isNull())
        self.assertEqual(image.pixelColor(10, 10).red(), 255)
        self.assertEqual(image.pixelColor(10, 10).blue(), 0)
        self.assertAlmostEqual(image.width() / image.height(), 192 / 120)
        self.assertTrue(self.page.camera_matrix.slots[1].preview.image.isNull())

    def test_disconnect_and_stale_frames_do_not_leave_a_live_image(self):
        with patch("calibration_system.ui.overview_page.time.monotonic", return_value=10):
            self.page.set_camera_frame("DB2189859", self.frame)
            self.page._refresh_camera_slots()
            self.assertFalse(self.page.camera_matrix.slots[0].preview.image.isNull())
        with patch("calibration_system.ui.overview_page.time.monotonic", return_value=13):
            self.page._refresh_camera_slots()
            self.assertTrue(self.page.camera_matrix.slots[0].preview.image.isNull())
            self.assertEqual(self.page.camera_matrix.slots[0].preview.message, "画面中断")
        self.owner.camera = None
        self.owner.selected = None
        self.page._refresh_camera_slots()
        self.assertNotIn("DB2189859", self.page._frames)
        self.assertEqual(self.page.camera_matrix.summary.text(), "1 / 6 已连接")

    def test_calibration_camera_uses_same_serial_slot_after_reparenting(self):
        self.owner.camera = None
        self.owner.selected = None
        self.owner.cam_lidar_page = SimpleNamespace(camera=object(), camera_selected=self.cam1)
        self.page.setParent(None)
        self.page.set_camera_frame("DB2189859", self.frame)
        self.page._refresh_camera_slots()
        self.assertIs(self.page._owner_window(), self.owner)
        self.assertFalse(self.page.camera_matrix.slots[0].preview.image.isNull())
        self.assertEqual(self.page.camera_matrix.summary.text(), "2 / 6 已连接")

    def test_frame_cache_is_bounded_and_throttled(self):
        with patch("calibration_system.ui.overview_page.time.monotonic", return_value=10):
            self.page.set_camera_frame("DB2189859", self.frame)
            key = self.page._frames["DB2189859"][0].cacheKey()
        with patch("calibration_system.ui.overview_page.time.monotonic", return_value=10.01):
            self.page.set_camera_frame("DB2189859", self.frame)
            self.assertEqual(self.page._frames["DB2189859"][0].cacheKey(), key)
        for number in range(8):
            self.page.set_camera_frame(str(number), self.frame)
        self.assertLessEqual(len(self.page._frames), 6)
        self.assertEqual(self.page._slot_serials[:2], ["DB2189859", "DB2189878"])

    def test_responsive_rows_and_preview_controls_do_not_overlap(self):
        self.page.setParent(None)
        self.page.show()
        for width, columns in ((1300, 3), (900, 2), (600, 1)):
            self.page.resize(width, 1400)
            for _ in range(5):
                self.app.processEvents()
            self.assertEqual(self.page.camera_matrix._columns, columns)
            slots = self.page.camera_matrix.slots
            for index, slot in enumerate(slots):
                self.assertLess(slot.preview.geometry().bottom(), slot.detail.geometry().top())
                for other in slots[index + 1:]:
                    self.assertFalse(slot.geometry().intersects(other.geometry()))


if __name__ == "__main__":
    unittest.main()
