import os
import runpy
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch


MODULE = Path(__file__).resolve().parents[1] / "tools/cam1_at128p/at128p_driver.py"


class AT128PDriverSelectionTest(unittest.TestCase):
    def load_default(self, home, override=None):
        env = {} if override is None else {"AT128P_START_SCRIPT": override}
        with patch.dict(os.environ, env, clear=True), patch.object(Path, "home", return_value=home):
            return runpy.run_path(str(MODULE))["DEFAULT_START_SCRIPT"]

    def test_new_machine_uses_existing_local_launcher(self):
        with tempfile.TemporaryDirectory() as folder:
            selected = self.load_default(Path(folder))
            self.assertEqual(selected, MODULE.with_name("start_local_lidar.sh"))
            self.assertTrue(selected.is_file())

    def test_existing_external_driver_is_preserved(self):
        with tempfile.TemporaryDirectory() as folder:
            home = Path(folder)
            legacy = home / "lidar_radar_drive_ubuntu22.04/scripts/start.sh"
            legacy.parent.mkdir(parents=True)
            legacy.touch()
            self.assertEqual(self.load_default(home), legacy)

    def test_explicit_override_is_not_silently_replaced(self):
        with tempfile.TemporaryDirectory() as folder:
            custom = Path(folder) / "custom-start.sh"
            self.assertEqual(self.load_default(Path(folder), str(custom)), custom)


if __name__ == "__main__":
    unittest.main()
