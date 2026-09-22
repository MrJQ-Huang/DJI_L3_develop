import stat
import tempfile
import time
import unittest
from pathlib import Path

from PyQt5.QtCore import QCoreApplication

from calibration_system.lidar.rosbag_controller import RosbagController


class LidarRosbagControllerTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QCoreApplication.instance() or QCoreApplication([])

    def pump(self, milliseconds=500):
        deadline = time.monotonic() + milliseconds / 1000.0
        while time.monotonic() < deadline:
            self.app.processEvents()
            time.sleep(0.01)

    def test_missing_ros2_reports_failure_without_raising(self):
        with tempfile.TemporaryDirectory() as folder:
            bag = Path(folder) / "bag"
            bag.mkdir()
            (bag / "metadata.yaml").write_text("rosbag2_bagfile_information: {}\n")
            controller = RosbagController(ros2_executable=Path(folder) / "missing")
            statuses = []
            finished = []
            controller.status.connect(statuses.append)
            controller.finished.connect(
                lambda operation, code: finished.append((operation, code)))

            self.assertFalse(controller.play(bag))

            self.assertEqual(finished, [("play", -1)])
            self.assertTrue(any("ros2" in item for item in statuses))
            self.assertFalse(controller.active)

    def test_fake_ros2_playback_starts_and_stops_asynchronously(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            fake_ros2 = root / "ros2"
            fake_ros2.write_text(
                "#!/bin/sh\n"
                "trap 'exit 0' INT TERM\n"
                "printf 'fake rosbag started\\n'\n"
                "while :; do sleep 0.05; done\n",
                encoding="utf-8",
            )
            fake_ros2.chmod(fake_ros2.stat().st_mode | stat.S_IXUSR)
            bag = root / "bag"
            bag.mkdir()
            (bag / "metadata.yaml").write_text("rosbag2_bagfile_information: {}\n")
            controller = RosbagController(
                ros2_executable=fake_ros2,
                stop_grace_ms=100,
            )
            states = []
            logs = []
            finished = []
            controller.playback.connect(states.append)
            controller.log.connect(logs.append)
            controller.finished.connect(
                lambda operation, code: finished.append((operation, code)))

            started_at = time.monotonic()
            self.assertTrue(controller.play(bag, rate=2.0, loop=True))
            self.assertLess(time.monotonic() - started_at, 0.2)
            self.pump(300)
            self.assertTrue(controller.is_playing)
            self.assertTrue(any("fake rosbag started" in item for item in logs))

            self.assertTrue(controller.stop())
            self.pump(1000)

            self.assertFalse(controller.active)
            self.assertEqual(states[0], True)
            self.assertEqual(states[-1], False)
            self.assertEqual(finished[-1][0], "play")

    def test_parameter_validation(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            fake_ros2 = root / "ros2"
            fake_ros2.write_text("#!/bin/sh\nexit 0\n", encoding="utf-8")
            fake_ros2.chmod(fake_ros2.stat().st_mode | stat.S_IXUSR)
            controller = RosbagController(ros2_executable=fake_ros2)

            self.assertFalse(controller.record(root, topics="relative_topic"))
            self.assertFalse(controller.play(root / "missing_bag"))
            self.assertFalse(controller.play(root, rate=0))
            self.assertFalse(controller.play(root, rate=float("nan")))


if __name__ == "__main__":
    unittest.main()
