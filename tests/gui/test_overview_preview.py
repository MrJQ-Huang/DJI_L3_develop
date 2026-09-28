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
        slot = self.page.camera_matrix.slots[0]
        self.assertEqual(slot.state.value.text(), "等待画面")
        self.assertIn("已连接 · 等待首帧", slot.preview.toolTip())
        with patch("calibration_system.ui.overview_page.time.monotonic", return_value=10):
            self.page.set_camera_frame("DB2189859", self.frame)
            self.page._refresh_camera_slots()
            self.assertFalse(slot.preview.image.isNull())
            self.assertEqual(slot.state.value.text(), "采集中")
        with patch("calibration_system.ui.overview_page.time.monotonic", return_value=13):
            self.page._refresh_camera_slots()
            self.assertTrue(slot.preview.image.isNull())
            self.assertEqual(slot.preview.message, "画面中断")
            self.assertEqual(slot.state.value.text(), "画面中断")
            self.assertIn("最近 2 秒未收到新画面", slot.preview.toolTip())
            self.assertEqual(slot.connection_button.text(), "断开")
            self.assertTrue(slot.connection_button.isEnabled())
        self.owner.camera = None
        self.owner.selected = None
        self.page._refresh_camera_slots()
        self.assertNotIn("DB2189859", self.page._frames)
        self.assertEqual(self.page.camera_matrix.summary.text(), "1 / 6 已连接")

    def test_global_activity_never_becomes_a_camera_workbench_tooltip(self):
        button = self.page.camera_matrix.open_button
        expected = "打开相机工作台：设备枚举、连接与图像预览"
        requested = []
        self.page.page_requested.connect(requested.append)
        for message in ("未检测到 ARS548，已跳过毫米波驱动启动",
                        "激光雷达采集已退出（代码 -1），请查看下方日志",
                        "发现 0 台相机", ""):
            self.page.set_activity(message, "warning")
            self.assertEqual(button.toolTip(), expected)
            self.assertEqual(self.page.header.toolTip(), "")
        button.click()
        self.assertEqual(requested, [1])

    def test_configured_missing_cameras_are_not_placeholder_slots(self):
        self.owner.camera = self.owner.secondary_camera = None
        self.owner.cameras = []
        # Keep old selections: a selection is not a current enumeration result.
        self.page._refresh_camera_slots()
        for slot, serial in zip(self.page.camera_matrix.slots[:2],
                                (self.cam1["serial"], self.cam2["serial"])):
            with self.subTest(serial=serial):
                self.assertEqual(slot.serial, serial)
                self.assertEqual(slot.state.value.text(), "未检测到")
                self.assertEqual(slot.preview.message, "未检测到")
                self.assertIn(serial, slot.preview.toolTip())
                self.assertIn("本次枚举未发现该序列号", slot.preview.toolTip())
                self.assertIn("刷新", slot.preview.toolTip())
                self.assertNotIn("预留槽位", slot.preview.toolTip())
                self.assertNotIn("等待真实设备接入", slot.preview.toolTip())
                self.assertFalse(slot.connection_button.isEnabled())
        for slot in self.page.camera_matrix.slots[2:]:
            self.assertEqual(slot.state.value.text(), "未配置")
            self.assertIsNone(slot.serial)
            self.assertFalse(slot.connection_button.isEnabled())
        self.assertEqual(self.page.camera_matrix.summary.text(), "0 / 6 已连接")

    def test_sdk_failure_is_explained_for_every_configured_camera(self):
        self.owner.camera = self.owner.secondary_camera = None
        self.owner.cameras = []
        self.owner.sdk = None
        self.page._slot_serials = [f"BOUND{index}" for index in range(1, 7)]
        self.page._refresh_camera_slots()
        for slot in self.page.camera_matrix.slots:
            with self.subTest(serial=slot.serial):
                self.assertEqual(slot.state.value.text(), "不可用")
                self.assertIn("MVS SDK 未加载", slot.preview.toolTip())
                self.assertFalse(slot.connection_button.isEnabled())
                self.assertNotIn("预留槽位", slot.preview.toolTip())
        self.assertEqual(self.page.camera_matrix.summary.text(), "0 / 6 已连接")

    def test_disconnected_calibration_selection_does_not_revive_old_enumeration(self):
        self.owner.camera = self.owner.secondary_camera = None
        self.owner.cameras = []
        self.owner.cam_lidar_page = SimpleNamespace(
            camera=None, camera_selected=self.cam1, camera_devices=[])
        self.page._refresh_camera_slots()
        slot = self.page.camera_matrix.slots[0]
        self.assertEqual(slot.state.value.text(), "未检测到")
        self.assertFalse(slot.connection_button.isEnabled())

    def test_live_calibration_owner_is_authoritative_when_main_enumeration_is_empty(self):
        self.owner.camera = self.owner.secondary_camera = None
        self.owner.cameras = []
        self.owner.sdk = None
        self.owner.camera_enumeration_error = "test failure"
        self.owner.cam_lidar_page = SimpleNamespace(
            camera=object(), camera_selected=self.cam1, camera_devices=[],
            camera_sdk=object())
        self.page._refresh_camera_slots()
        slot = self.page.camera_matrix.slots[0]
        self.assertEqual(slot.state.value.text(), "等待画面")
        self.assertIn("已连接 · 等待首帧", slot.preview.toolTip())
        self.assertIn(self.cam1["ip"], slot.preview.toolTip())
        self.assertEqual(slot.connection_button.text(), "断开")
        self.assertTrue(slot.connection_button.isEnabled())
        self.page.set_camera_frame(self.cam1["serial"], self.frame)
        self.page._refresh_camera_slots()
        self.assertEqual(slot.state.value.text(), "采集中")
        self.assertFalse(slot.preview.image.isNull())
        self.assertEqual(self.page.camera_matrix.summary.text(), "1 / 6 已连接")

    def test_unmapped_device_is_reported_without_replacing_six_configured_positions(self):
        configured = [f"BOUND{index}" for index in range(1, 7)]
        self.page._slot_serials = configured.copy()
        unknown = dict(serial="UNMAPPED7", model="MV-CS023-10GC", ip="192.168.1.220")
        self.owner.cameras = [unknown]
        self.owner.camera = object()
        self.owner.selected = unknown
        self.owner.secondary_camera = None
        self.page._refresh_camera_slots()
        self.assertEqual(self.page._slot_serials, configured)
        self.assertEqual([slot.serial for slot in self.page.camera_matrix.slots], configured)
        self.assertIn("1 未绑定", self.page.camera_matrix.summary.text())
        self.assertIn("UNMAPPED7", self.page.camera_matrix.open_button.toolTip())

    def test_failed_enumeration_cannot_enable_connections_from_old_devices(self):
        self.owner.camera = self.owner.secondary_camera = None
        self.owner.camera_enumeration_error = "test failure"
        # Stale successful enumeration data must not look current after failure.
        self.page._refresh_camera_slots()
        for slot in self.page.camera_matrix.slots[:2]:
            self.assertEqual(slot.state.value.text(), "枚举失败")
            self.assertIn("test failure", slot.preview.toolTip())
            self.assertFalse(slot.connection_button.isEnabled())

    def test_connection_transitions_disable_repeated_requests(self):
        self.owner.camera = self.owner.secondary_camera = None
        serial = self.cam1["serial"]
        self.owner.preview_workers = {
            serial: SimpleNamespace(active=False, selected=self.cam1)}
        self.page._refresh_camera_slots()
        slot = self.page.camera_matrix.slots[0]
        self.assertEqual(slot.state.value.text(), "连接中")
        self.assertEqual(slot.connection_button.text(), "连接中")
        self.assertFalse(slot.connection_button.isEnabled())
        self.owner.preview_workers = {}
        self.owner._stopping_preview_workers = {serial: object()}
        self.page._refresh_camera_slots()
        self.assertEqual(slot.state.value.text(), "断开中")
        self.assertEqual(slot.connection_button.text(), "断开中")
        self.assertFalse(slot.connection_button.isEnabled())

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
        for width in (1300, 900, 600):
            self.page.resize(width, 440)
            for _ in range(5):
                self.app.processEvents()
            self.assertEqual(self.page.camera_matrix._columns, 3)
            slots = self.page.camera_matrix.slots
            for index, slot in enumerate(slots):
                self.assertLess(slot.connection_button.geometry().bottom(), slot.preview.geometry().top())
                self.assertTrue(slot.rect().contains(slot.preview.geometry()))
                self.assertIn(slot.serial or "未绑定", slot.preview.toolTip())
                for other in slots[index + 1:]:
                    self.assertFalse(slot.geometry().intersects(other.geometry()))


if __name__ == "__main__":
    unittest.main()
