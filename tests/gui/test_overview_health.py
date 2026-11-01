"""Offline coverage for the overview device-health summary."""

import os
import unittest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PyQt5.QtWidgets import QApplication, QWidget

from calibration_system.ui.overview_page import OverviewPage


class OverviewHealthTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        self.owner = QWidget()
        self.owner.cameras = []
        self.owner.sdk = None
        self.page = OverviewPage(self.owner)
        self.page._camera_refresh_timer.stop()
        self.page._health_refresh_timer.stop()
        self.page._refresh_health_summary()

    def tearDown(self):
        self.page.close()
        self.owner.close()
        self.page.deleteLater()
        self.owner.deleteLater()
        self.app.processEvents()

    def test_health_band_has_one_card_per_runtime_link(self):
        summary = self.page.camera_matrix.health_summary
        self.assertEqual(tuple(summary.cards), ("camera", "lidar", "radar", "ros", "network"))
        self.assertEqual(summary.cards["camera"].metric.text(), "0 / 6 路")
        self.assertEqual(summary.objectName(), "overviewHealthPanel")

    def test_health_drawer_is_collapsed_without_consuming_camera_wall_space(self):
        summary = self.page.camera_matrix.health_summary
        toggle = self.page.camera_matrix.health_toggle
        self.page.setParent(None)
        self.page.show()
        self.app.processEvents()
        self.assertFalse(summary.is_expanded())
        self.assertFalse(summary.isVisible())
        self.assertFalse(toggle.isChecked())
        toggle.click()
        self.assertTrue(summary.is_expanded())
        self.assertTrue(summary.isVisible())
        self.assertTrue(toggle.isChecked())
        toggle.click()
        self.assertFalse(summary.is_expanded())
        self.assertFalse(summary.isVisible())

    def test_sensor_states_flow_to_health_cards_without_hardware(self):
        self.page.set_sensor_state("camera", "已连接", "1 台相机；实时帧状态见六路预览", "online")
        self.page.set_sensor_state("lidar", "等待数据", "LIVE · 等待首帧", "warning")
        self.page.set_sensor_state("radar", "在线", "角反 Marker 数据链路", "online")
        summary = self.page.camera_matrix.health_summary
        self.assertEqual(summary.cards["camera"].state.text(), "在线")
        self.assertEqual(summary.cards["camera"].metric.text(), "0 / 6 路")
        self.assertEqual(summary.cards["lidar"].state.text(), "数据中断")
        self.assertEqual(summary.cards["radar"].state.text(), "在线")
        self.assertIn("角反", summary.cards["radar"].toolTip())

    def test_optional_owner_heartbeat_and_latency_are_shown(self):
        self.owner.sensor_health = {
            "camera": {"heartbeat": "刚刚", "latency_ms": 8},
            "lidar": {"latency_ms": 12.5},
        }
        self.page.set_sensor_state("camera", "在线", "接收中", "online")
        self.page.set_sensor_state("lidar", "在线", "点云接收中", "online")
        summary = self.page.camera_matrix.health_summary
        self.assertIn("心跳 刚刚", summary.cards["camera"].metric.text())
        self.assertIn("延迟 8 ms", summary.cards["camera"].metric.text())
        self.assertIn("延迟 12.5 ms", summary.cards["lidar"].metric.text())

    def test_health_band_reflows_without_horizontal_overflow(self):
        self.page.setParent(None)
        self.page.show()
        for width in (1300, 900, 600, 430):
            self.page.resize(width, 440)
            for _ in range(4):
                self.app.processEvents()
            summary = self.page.camera_matrix.health_summary
            self.assertIn(summary._columns, (1, 2, 3, 5))
            self.assertEqual(self.page.camera_matrix.geometry(), self.page.rect())
            self.assertLessEqual(summary.geometry().right(), self.page.width())


if __name__ == "__main__":
    unittest.main()
