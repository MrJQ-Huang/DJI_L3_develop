import unittest
from types import SimpleNamespace

import numpy as np

from fusion_tracker import CrossModalFuser, GeometricClusterAssistor, Projection, Proposal, Track3DManager
from fusion_tracker import load_extrinsics


def person(x, y):
    return np.array([(x + dx, y + dy, z, 25, 0) for dx in np.arange(-.12, .14, .06)
                     for dy in np.arange(-.20, .22, .06) for z in np.arange(.19, 1.78, .06)])


class FusionTest(unittest.TestCase):
    def setUp(self):
        camera = SimpleNamespace(k=[300, 0, 320, 0, 300, 240, 0, 0, 1], d=[],
                                 width=640, height=480)
        pose = dict(uav_height_m=0.55, level_from_lidar=np.eye(3))
        self.projection = Projection(camera, load_extrinsics(), pose)
        self.fuser = CrossModalFuser()
        self.geometry = GeometricClusterAssistor()

    def test_front_and_back_and_occlusion(self):
        front = np.array([3., .1, .86, .62, .62, 1.7, 0, .65])
        back = front.copy()
        back[0] = -3
        points = np.vstack([person(3, .1), person(-3, .1)])
        rgb = [np.r_[self.projection.bounds(front), .9]]
        proposals = self.fuser.detect([front, back], self.geometry.detect(points), points, rgb,
                                      self.projection, .28, .35)
        self.assertEqual({p.source for p in proposals}, {'lidar', 'fused'})
        tracker = Track3DManager()
        first = tracker.update(proposals, 1., 0)
        self.assertEqual(len(first), 1)
        second = tracker.update(proposals, 1.1, 0)
        self.assertEqual(len(second), 2)
        for i in range(4):
            self.assertEqual([t['id'] for t in tracker.update([], 1.2 + .1 * i, 0)],
                             [t['id'] for t in second])
        self.assertEqual(tracker.update([], 1.6, 0), [])

    def test_near_person_lift(self):
        points = person(1.04, -.03)
        box = np.array([1.04, -.03, .87, .5, .5, 1.68, 0, .9])
        rgb = [np.r_[self.projection.bounds(box), .9]]
        for geometry in ([], self.geometry.detect(points)):
            proposals = self.fuser.detect([], geometry, points, rgb, self.projection, .28, .35)
            self.assertEqual(len(proposals), 1)
            self.assertEqual(proposals[0].source, 'frustum')
            self.assertLess(abs(proposals[0].box[0] - 1.04), .16)

    def test_wall_table_and_chair(self):
        wall = [(x, 2., z) for x in np.arange(-2, 2, .06) for z in np.arange(.18, 2, .06)]
        table = [(x, y, .73) for x in np.arange(1.2, 2.7, .05) for y in np.arange(-.7, 0, .05)]
        chair = [(x, y, z) for x in np.arange(-1.4, -.95, .05) for y in np.arange(-.6, -.2, .05)
                 for z in np.arange(.18, .99, .06)]
        xyz = np.array(wall + table + chair)
        points = np.c_[xyz, np.ones((len(xyz), 2))]
        self.assertEqual(self.fuser.detect([], self.geometry.detect(points), points, [],
                                           self.projection, .28, .35), [])

    def test_weak_box_needs_strict_geometry_or_camera(self):
        partial = np.array([-4., 0., .56, .55, .28, 1.09, 0., .24])
        elevated = np.array([-3., 1., 2.10, .5, .5, 1.20, 0., .89])
        fixture = Proposal(partial.copy(), 'lidar', False)
        cloud = np.empty((0, 5))
        self.assertEqual(self.fuser.detect([partial, elevated], [fixture], cloud, [], self.projection, .28, .35), [])
        fixture.strict = True
        self.assertEqual(len(self.fuser.detect([partial], [fixture], cloud, [], self.projection, .28, .35)), 1)


if __name__ == '__main__':
    unittest.main()
