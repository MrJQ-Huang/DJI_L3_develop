"""Operator-facing FAST-Calib context summary regressions."""

import json
import os
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PyQt5.QtWidgets import QApplication, QFrame

from calibration_system.core.theme import apply_theme
from calibration_system.lidar.cam1_at128p_page import Cam1At128pCalibPage


class FastCalibContextTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])
        apply_theme(cls.app)

    def flush(self):
        for _ in range(3):
            self.app.processEvents()

    def make_page(self, session):
        patcher = patch.object(Cam1At128pCalibPage, "refresh_camera_devices")
        patcher.start()
        self.addCleanup(patcher.stop)
        page = Cam1At128pCalibPage(initial_session=Path(session))
        self.addCleanup(page.close)
        self.addCleanup(page.deleteLater)
        return page

    def test_context_tracks_real_serial_and_workflow_stage(self):
        page = self.make_page("/nonexistent/fast-calib-context")
        page.camera_combo.addItem("MV-CS023  DB2189874  192.168.1.20", "DB2189874")
        page.camera_combo.setCurrentIndex(0)
        self.flush()
        self.assertEqual(page.context_values["camera"].text(), "DB2189874")
        self.assertEqual(page.context_details["camera"].text(), "等待连接")
        self.assertEqual(page.context_values["quality"].text(), "待配置内参")
        self.assertEqual(page.context_values["frame"].text(), "LiDAR → Camera")
        self.assertEqual(page.context_details["frame"].text(), "hesai_lidar → camera optical")
        self.assertIn("T_camera_from_lidar", page.context_values["frame"].toolTip())
        page.workflow_tabs.setCurrentIndex(1)
        self.flush()
        self.assertEqual(page.context_values["progress"].text(), "2/3 · 观测与采集")
        self.assertEqual(page.workflow_stage_progress.value(), 2)
        page.workflow_tabs.setCurrentIndex(2)
        self.flush()
        self.assertEqual(page.context_values["progress"].text(), "3/3 · ROI 与求解")

    def test_context_reports_scene_quality_without_claiming_online_hardware(self):
        with tempfile.TemporaryDirectory() as root:
            session = Path(root) / "session"
            (session / "scene_20261011_120000").mkdir(parents=True)
            (session / "scene_20261011_120100").mkdir(parents=True)
            (session / "scene_20261011_120200").mkdir(parents=True)
            intrinsics = Path(root) / "intrinsics.json"
            intrinsics.write_text(json.dumps({"camera_serial": "DB2189874"}), encoding="utf-8")
            page = self.make_page(session)
            page.camera_combo.addItem("camera DB2189874", "DB2189874")
            page.camera_combo.setCurrentIndex(0)
            page.intrinsics.setText(str(intrinsics))
            self.flush()
            self.assertEqual(page.context_values["scene"].text(), "scene_20261011_120200")
            self.assertEqual(page.context_details["scene"].text(), "3 组已采集 · 会话目录")
            self.assertEqual(page.context_values["quality"].text(), "可检查")
            self.assertEqual(page.context_quality.property("state"), "good")
            self.assertEqual(page.camera_status.text(), "相机未连接")

    def test_context_result_metrics_show_tf_residual_and_validation(self):
        with tempfile.TemporaryDirectory() as root:
            session = Path(root) / "session"
            result = session / "fast_calib_results" / "calibration_20261011" / "multi" / "extrinsics.json"
            result.parent.mkdir(parents=True)
            result.write_text(json.dumps({
                "source_frame": "at128p_lidar",
                "held_out": [3],
                "successful_extraction": [1, 2, 3],
                "per_scene_metrics": [{"rms_mm": 4.0}, {"rms_mm": 6.0}],
            }), encoding="utf-8")
            page = self.make_page(session)
            page.refresh_summary()
            self.assertEqual(page.metric_values["transform"].text(), "T_camera←at128p_lidar")
            self.assertEqual(page.metric_values["residual"].text(), "5.00 mm")
            self.assertEqual(page.metric_values["validation"].text(), "1/1")

    def test_invalid_result_files_do_not_crash_or_claim_a_solved_calibration(self):
        invalid_results = (
            "{invalid JSON",
            "[]",
            json.dumps({"per_scene_metrics": [{"rms_mm": "invalid"}]}),
            json.dumps({"per_scene_metrics": [{"rms_mm": float("nan")}]}),
            json.dumps({"per_scene_metrics": [{"rms_mm": -1}]}),
            json.dumps({"held_out": [[1]], "successful_extraction": [1]}),
        )
        with tempfile.TemporaryDirectory() as root:
            session = Path(root) / "session"
            result = session / "fast_calib_results" / "calibration_20261011" / "multi" / "extrinsics.json"
            result.parent.mkdir(parents=True)
            page = self.make_page(session)
            for content in invalid_results:
                with self.subTest(content=content):
                    result.write_text(content, encoding="utf-8")
                    page.refresh_summary()
                    self.assertEqual(page.metric_values["transform"].text(), "结果异常")
                    self.assertEqual(page.metric_values["residual"].text(), "—")
                    self.assertEqual(page.metric_values["validation"].text(), "—")
                    self.assertEqual(page.context_quality.text(), "结果异常")
                    self.assertEqual(page.context_quality.property("state"), "error")

    def test_context_panel_stays_responsive_at_small_width(self):
        page = self.make_page("/nonexistent/fast-calib-context")
        page.show()
        panel = page.findChild(QFrame, "fastCalibContextPanel")
        for width in (600, 900, 1600):
            page.resize(width, 560)
            self.flush()
            self.assertLessEqual(panel.width(), page.width())
            self.assertGreater(panel.height(), 0)
            self.assertTrue(all(widget.isVisible() for widget in page.context_values.values()))


if __name__ == "__main__":
    unittest.main()
