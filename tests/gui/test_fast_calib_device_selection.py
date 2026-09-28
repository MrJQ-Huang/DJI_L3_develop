"""Selected camera identity must survive every GUI subprocess boundary."""
import json
import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
from PyQt5.QtWidgets import QApplication
from calibration_system.core.theme import apply_theme
from calibration_system.lidar.cam1_at128p_page import Cam1At128pCalibPage

MODULE = "calibration_system.lidar.cam1_at128p_page"


class FastCalibDeviceSelectionTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])
        apply_theme(cls.app)

    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        refresh = patch.object(Cam1At128pCalibPage, "refresh_camera_devices")
        refresh.start()
        self.addCleanup(refresh.stop)
        self.page = Cam1At128pCalibPage(initial_session=self.root)
        self.app.processEvents()
        self.intrinsics = {}
        for serial in ("DB2189859", "DB2189878"):
            path = self.root / f"{serial}.json"
            path.write_text(json.dumps({"camera_serial": serial}), encoding="utf-8")
            self.intrinsics[serial] = path
        recommended = patch.object(self.page, "_recommended_intrinsics",
                                   side_effect=lambda serial: self.intrinsics.get(serial))
        recommended.start()
        self.addCleanup(recommended.stop)

    def tearDown(self):
        # Every subprocess is mocked; never signal a real process from cleanup.
        self.page.preview_process = self.page.operation_process = self.page.solver_window_process = None
        self.page.shutdown()
        self.page.close()
        self.page.deleteLater()
        self.app.processEvents()

    def choose_second_camera(self):
        self.page.camera_combo.addItem("first device", "DB2189859")
        self.page.camera_combo.addItem("second device", "DB2189878")
        self.page.camera_combo.setCurrentIndex(1)

    def test_no_device_selection_never_falls_back_to_cam1(self):
        self.assertEqual(self.page.selected_camera_serial(), "")
        self.assertFalse(self.page.intrinsics.text())
        self.assertFalse(self.page.camera_connect_button.isEnabled())
        self.assertFalse(self.page.preview_button.isEnabled())
        with patch(MODULE + ".QProcess") as process, \
                patch.object(self.page, "_ensure_camera_sdk") as sdk:
            self.page.connect_camera()
            self.page.start_preview()
            process.assert_not_called()
            sdk.assert_not_called()
        self.assertIn("选择相机", self.page.state_label.toolTip())

    def test_selection_updates_identity_intrinsics_and_plain_camera_labels(self):
        self.choose_second_camera()
        self.assertEqual(self.page.selected_camera_serial(), "DB2189878")
        self.assertEqual(self.page.intrinsics.text(), str(self.intrinsics["DB2189878"]))
        self.assertIn("DB2189878", self.page.camera_header.detail.text())
        self.assertEqual(self.page.camera_connect_button.text(), "连接相机")
        self.assertNotIn("cam1", self.page.camera_preview.text())
        self.page.camera_combo.addItem("uncalibrated device", "NEW_CAMERA")
        self.page.camera_combo.setCurrentIndex(2)
        self.assertFalse(self.page.intrinsics.text(), "Never keep another camera's K/D")

    def test_preview_and_solver_commands_use_same_selected_serial_and_intrinsics(self):
        self.choose_second_camera()
        with patch(MODULE + ".QProcess") as process, \
                patch.object(Path, "is_file", return_value=True):
            self.page.start_preview()
            arguments = process.return_value.start.call_args.args
            command = arguments[1][-1]
            self.assertIn("--serial DB2189878", command)
            self.assertNotIn("--serial DB2189859", command)
            self.assertIn(str(self.intrinsics["DB2189878"]), command)
            self.assertFalse(self.page.camera_combo.isEnabled())
            self.page.preview_process = None
        for operation in ("roi", "check", "solve"):
            _, args = self.page.operation_command(operation)
            self.assertEqual(args[args.index("--serial") + 1], "DB2189878")
            self.assertEqual(args[args.index("--intrinsics") + 1], str(self.intrinsics["DB2189878"]))
        with patch(MODULE + ".QProcess") as process:
            self.page.open_solver_window()
            args = process.return_value.start.call_args.args[1]
            self.assertEqual(args[args.index("--serial") + 1], "DB2189878")
            self.assertEqual(args[args.index("--intrinsics") + 1], str(self.intrinsics["DB2189878"]))
            self.page.solver_window_process = None

    def test_mixed_session_or_mismatched_intrinsics_reject_before_start(self):
        self.choose_second_camera()
        self.page.intrinsics.setText(str(self.intrinsics["DB2189859"]))
        with patch(MODULE + ".QProcess") as process, patch.object(Path, "is_file", return_value=True):
            self.page.start_preview()
            process.assert_not_called()
        self.assertIn("不属于所选相机", self.page.state_label.toolTip())
        self.page.intrinsics.setText(str(self.intrinsics["DB2189878"]))
        scene = self.root / "scene_001"
        scene.mkdir()
        (scene / "image.json").write_text('{"camera_serial": "DB2189859"}', encoding="utf-8")
        with patch(MODULE + ".QProcess") as process, patch.object(Path, "is_file", return_value=True):
            self.page.start_preview()
            process.assert_not_called()
        for operation in ("roi", "check", "solve"):
            with patch(MODULE + ".QProcess") as process:
                self.page.start_operation(operation)
                process.assert_not_called()
            self.assertIn("不匹配", self.page.state_label.toolTip())

    def test_current_result_does_not_fall_back_to_historical_cam1(self):
        with patch.object(self.page, "_open_path") as open_path:
            self.page.open_latest_result()
            open_path.assert_not_called()
        self.assertIn("当前会话尚无标定结果", self.page.state_label.toolTip())
        self.assertFalse(self.page.open_result_button.isEnabled())


if __name__ == "__main__":
    unittest.main()
