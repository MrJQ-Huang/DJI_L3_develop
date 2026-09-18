import unittest

import numpy as np

from calibration_system.radar.calibration import (
    rigid_transform,
    rotation_to_quaternion,
    rotation_to_rpy,
)


class RadarCalibrationTest(unittest.TestCase):
    def test_recovers_known_rigid_transform(self):
        source = np.array([
            [3.0, -1.0, 0.2],
            [6.0, 2.0, -0.1],
            [9.0, -2.5, 0.8],
            [12.0, 1.5, 1.2],
            [7.0, 0.5, 2.0],
        ])
        angle = np.deg2rad(12.0)
        expected_rotation = np.array([
            [np.cos(angle), -np.sin(angle), 0.0],
            [np.sin(angle), np.cos(angle), 0.0],
            [0.0, 0.0, 1.0],
        ])
        expected_translation = np.array([0.45, -0.18, 0.92])
        target = (expected_rotation @ source.T).T + expected_translation

        rotation, translation = rigid_transform(source, target)

        np.testing.assert_allclose(rotation, expected_rotation, atol=1e-12)
        np.testing.assert_allclose(translation, expected_translation, atol=1e-12)
        np.testing.assert_allclose(
            rotation_to_rpy(rotation), [0.0, 0.0, angle], atol=1e-12)
        self.assertAlmostEqual(np.linalg.norm(rotation_to_quaternion(rotation)), 1.0)

    def test_rejects_collinear_points(self):
        points = np.array([[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [2.0, 0.0, 0.0]])
        with self.assertRaisesRegex(RuntimeError, "共线"):
            rigid_transform(points, points)


if __name__ == "__main__":
    unittest.main()
