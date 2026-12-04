import unittest
from math import radians

import numpy as np

from models import detect_hemispheres
from pointcloud_prep import Attitude, GroundCloud, rotation_vector, yaw_rotation


class GroundCloudTest(unittest.TestCase):
    def test_tilts_and_heights_preserve_head(self):
        grid = np.array([(x, y, 0, 10) for x in np.linspace(1, 4, 20) for y in np.linspace(-2, 2, 20)])
        world = np.vstack((grid, (3, 0, 1.75, 20), (3, 0, 2.70, 20)))
        tilt = rotation_vector([radians(15), radians(-15), 0])
        for scale, height in ((1, 0.2), (9.81, 1.8)):
            imu = Attitude()
            imu.push(1, 1, tilt.T @ [0, 0, scale], [0, 0, 0])
            actual = world.copy()
            actual[:, 2] -= height
            actual[:, :3] = actual[:, :3] @ tilt
            aligned = GroundCloud(imu).process(actual, 1, 1)
            self.assertAlmostEqual(aligned.pose['uav_height_m'], height, places=4)
            self.assertTrue(aligned.pose['imu_valid'])
            np.testing.assert_allclose(aligned.single[:-1, 2], 0, atol=1e-5)
            self.assertAlmostEqual(aligned.single[-1, 2], 1.75, places=4)

    def test_yaw_history_is_reoriented_to_latest_heading(self):
        imu = Attitude()
        ground = GroundCloud(imu)
        imu.push(1, 1, [0, 0, 1], [0, 0, 0])
        ground.process(np.array([[2, 0, 0, 20]]), 1, 1)
        imu.push(1.05, 1.05, [0, 0, 1], [0, 0, 4])
        latest = np.array([[2, 0, 0, 20]], dtype=float)
        latest[:, :3] = latest[:, :3] @ yaw_rotation(0.2)
        cloud = ground.process(latest, 1.05, 1.05)
        np.testing.assert_allclose(cloud.sweeps[0, :3], cloud.sweeps[1, :3], atol=1e-5)
        np.testing.assert_allclose(cloud.sweeps[:, 4], [0.05, 0], atol=1e-5)

    def test_legacy_model_is_called_for_both_sides(self):
        def infer(points, threshold):
            self.assertTrue((points[:, 0] >= 0).all())
            self.assertAlmostEqual(float(points[0, 2]), -0.73, places=4)
            self.assertAlmostEqual(float(points[0, 3]), 0.55, places=4)
            return np.array([[*points[0, :3], 0.8, 0.6, 1.75, 0, threshold]])

        xyzi = np.array([[3, 2, 1, 255], [-3, -2, 1, 255]], dtype=np.float32)
        boxes = detect_hemispheres(xyzi, infer, 0.5)
        np.testing.assert_allclose(boxes[:, :3], xyzi[:, :3], atol=1e-5)


if __name__ == '__main__':
    unittest.main()
