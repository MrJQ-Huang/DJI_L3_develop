"""Selected-camera capture and offline preflight checks without ROS or hardware."""

import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import cv2
import numpy as np

from tools.cam1_at128p import capture_lidar_pair, fast_calib_runner


SERIAL = "DB2189878"


class SelectedCameraCaptureTest(unittest.TestCase):
    def capture(self, root, image_serial=SERIAL, fallback=False):
        recorder = Mock()
        recorder.poll.return_value = None

        def start_recorder(command, **_kwargs):
            bag = Path(command[command.index("-o") + 1])
            bag.mkdir()
            (bag / "metadata.yaml").write_text(
                "rosbag2_bagfile_information:\n  message_count: 20\n", encoding="utf-8")
            return recorder

        def snapshot(path):
            path.with_suffix(".json").write_text(json.dumps({
                "camera_serial": image_serial,
                "capture_unix_ns": 15_000_000_000,
                "frame": {"width": 1280, "height": 720, "lost_packets": 0},
                "image_stats": {"p99": 128},
            }), encoding="utf-8")

        def fallback_snapshot(command, **_kwargs):
            self.assertEqual(command[command.index("--serial") + 1], SERIAL)
            snapshot(Path(command[command.index("--output") + 1]))

        with (patch.object(capture_lidar_pair.subprocess, "Popen", side_effect=start_recorder),
              patch.object(capture_lidar_pair.subprocess, "run", side_effect=fallback_snapshot) as run,
              patch.object(capture_lidar_pair, "bag_state", return_value=(20, 10_000_000_000, 20_000_000_000)),
              patch.object(capture_lidar_pair.time, "sleep"),
              patch.object(capture_lidar_pair.time, "monotonic", side_effect=[0, 1, 12])):
            result = capture_lidar_pair.capture(root, snapshot=None if fallback else snapshot, serial=SERIAL)
            self.assertEqual(run.call_count, int(fallback))
        report = json.loads(next(root.glob("scene_*/capture_result.json")).read_text(encoding="utf-8"))
        return result, report

    def test_selected_camera_metadata_keeps_native_non_cam1_resolution(self):
        with tempfile.TemporaryDirectory() as directory:
            success, report = self.capture(Path(directory))
            self.assertTrue(success)
            self.assertEqual(report["camera_serial"], SERIAL)
            self.assertEqual(report["status"], "CAPTURE_OK_NOT_CALIBRATED")
            self.assertFalse(report["hardware_synchronized"])

    def test_mismatched_snapshot_is_never_marked_as_successful_capture(self):
        with tempfile.TemporaryDirectory() as directory:
            success, report = self.capture(Path(directory), image_serial="DB2189859")
            self.assertFalse(success)
            self.assertEqual(report["status"], "INCOMPLETE")
            self.assertIn("序列号", report["error"])

    def test_independent_snapshot_cli_receives_selected_serial(self):
        with tempfile.TemporaryDirectory() as directory:
            success, report = self.capture(Path(directory), fallback=True)
            self.assertTrue(success)
            self.assertEqual(report["camera_serial"], SERIAL)


class SelectedCameraOfflinePreflightTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.intrinsics = self.root / "intrinsics.json"
        self.intrinsics.write_text(json.dumps({
            "camera_serial": SERIAL,
            "image_size": [4, 3],
            "K": [[100, 0, 2], [0, 100, 1], [0, 0, 1]],
            "D": [0, 0, 0, 0, 0],
        }), encoding="utf-8")
        self.scenes = []
        for index in range(3):
            scene = self.root / f"scene_{index:03d}"
            (scene / "at128p").mkdir(parents=True)
            (scene / "at128p" / "test.db3").touch()
            cv2.imwrite(str(scene / "image.png"), np.zeros((3, 4, 3), dtype=np.uint8))
            (scene / "image.json").write_text(json.dumps({"camera_serial": SERIAL}), encoding="utf-8")
            (scene / "capture_result.json").write_text(json.dumps({
                "camera_serial": SERIAL, "status": "CAPTURE_OK_NOT_CALIBRATED"}), encoding="utf-8")
            (scene / "fast_calib_roi.json").write_text(json.dumps({
                f"{axis}_{bound}": value for axis in "xyz"
                for bound, value in (("min", -1), ("max", 1))}), encoding="utf-8")
            self.scenes.append(scene)
        self.args = SimpleNamespace(
            session=self.root, intrinsics=self.intrinsics, adapter=self.root / "adapter",
            roi_source=None, roi_margin=0.1, holdout=0, dry_run=True,
            serial=SERIAL, allow_legacy_identity=False)

    def test_valid_selected_camera_checks_without_ros_or_solver_processes(self):
        with patch.object(fast_calib_runner.subprocess, "run") as run:
            self.assertIsNone(fast_calib_runner.run(self.args))
            run.assert_not_called()
        self.assertFalse((self.root / "fast_calib_results").exists())

    def test_every_actual_image_must_match_intrinsics_not_only_first_scene(self):
        cv2.imwrite(str(self.scenes[1] / "image.png"), np.zeros((3, 5, 3), dtype=np.uint8))
        with self.assertRaisesRegex(RuntimeError, "scene_001.*分辨率"):
            fast_calib_runner.run(self.args)
        self.assertFalse((self.root / "fast_calib_results").exists())

    def test_mixed_session_is_rejected_before_writing_outputs(self):
        for name in ("image.json", "capture_result.json"):
            path = self.scenes[2] / name
            data = json.loads(path.read_text(encoding="utf-8"))
            data["camera_serial"] = "DB2189859"
            path.write_text(json.dumps(data), encoding="utf-8")
        with self.assertRaisesRegex(RuntimeError, "混用"):
            fast_calib_runner.run(self.args)
        self.assertFalse((self.root / "fast_calib_results").exists())


if __name__ == "__main__":
    unittest.main()
