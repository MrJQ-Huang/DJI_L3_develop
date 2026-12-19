"""Regression for the shared Livox coordinate convention and exact FAST-LIO pairing."""

import json
from pathlib import Path
import tempfile
from types import SimpleNamespace as NS
import unittest
import struct
import numpy as np

from dataset_recorder import UavDatasetRecorder, pack_tbin_lz4, unpack_tbin_lz4
from lio_bridge import LioBridge, RawScan, ScanReference, body_from_ground, inverse
from lio_bridge import load_body_from_lidar, rigid, transform_points


def header(ns, frame):
    return NS(stamp=NS(sec=ns // 1_000_000_000, nanosec=ns % 1_000_000_000), frame_id=frame)


def odom(t, x):
    return NS(header=header(t, 'camera_init'), child_frame_id='body',
              pose=NS(pose=NS(position=NS(x=x, y=0, z=0), orientation=NS(x=0, y=0, z=0, w=1))))


class LioBridgeTest(unittest.TestCase):
    def test_custom_preserves_end_ns_and_reflectivity(self):
        base = 1_795_000_000_000_000_026
        topic = b'livox_frame\0'
        data = b'\0\1\0\0' + struct.pack('<iII', *divmod(base, 1_000_000_000), len(topic)) + topic
        data += b'\0' * (-(len(data) - 4) % 8)
        data += struct.pack('<QI4xI', base, 3, 3)
        data += b''.join(struct.pack('<IfffBBBB', t, 1, 0, .1, 36, 0, 0, 0)
                         for t in (100, 97_000_000, 70))
        scan = RawScan.from_serialized(data[:-1])
        self.assertEqual(scan.end_ns, base + 97_000_000)
        self.assertEqual(scan.base_ns, base)
        np.testing.assert_array_equal(scan.points[:, 3], [36, 36, 36])
        self.assertEqual(scan.points_5d.shape, (3, 5))
        np.testing.assert_allclose(scan.points_5d[:, 4], [100e-9, 97e-3, 70e-9], rtol=1e-6)

    def test_inverse_pitch_and_odom_pair_use_body_once(self):
        body = load_body_from_lidar()
        theta = np.deg2rad(10)
        rotation = [[np.cos(theta), 0, np.sin(theta)], [0, 1, 0], [-np.sin(theta), 0, np.cos(theta)]]
        np.testing.assert_allclose(body[:3, :3] @ rotation, np.eye(3), atol=1e-12)
        pose = {'level_from_lidar': np.eye(3), 'uav_height_m': .6}
        transform = body_from_ground(body, pose)
        p = np.array([[2, -.5, .4]])
        np.testing.assert_allclose(transform_points(inverse(transform), transform_points(transform, p)), p)
        bridge = LioBridge(body)
        t = 1_000_000_000
        bridge.add_raw(ScanReference(t, 2, 3, pose))
        bridge.add_cloud(NS(header=header(t, 'uav1/lidar_link'), width=2))
        self.assertIsNone(bridge.select_scan(2))
        bridge.add_odometry(odom(t, 0.))
        sample = bridge.select_scan(2)
        self.assertEqual(sample[1].stamp, t)
        self.assertIsNone(bridge.select_scan(2))
        late = t + 900_000_000
        bridge.add_odometry(odom(late, 0.))
        self.assertEqual(bridge.reset_id, 1)

    def test_target_rebasing_removes_aircraft_translation(self):
        bridge = LioBridge(np.eye(4))
        pose = {'level_from_lidar': np.eye(3), 'uav_height_m': 0.}
        for stamp, x in [(1_000_000_000, 0.), (1_100_000_000, .25)]:
            bridge.add_odometry(odom(stamp, x))
        tracks = [{'id': 1, 'box': [3., .2, .8, .6, .5, 1.6, 0., .8], 'yaw': 0., 'score': .8}]
        reference = ScanReference(1_000_000_000, 2., 3, pose)
        current = bridge.odometry[-1]
        moved = bridge.move_tracks((tracks, 2., 0., 'centerpoint', reference), current, np.eye(4))
        np.testing.assert_allclose(moved[0]['box'][:3], [2.75, .2, .8])
        np.testing.assert_allclose(transform_points(rigid(np.eye(3), current.position), moved[0]['box'][:3]),
                                   tracks[0]['box'][:3])

    def test_high_speed_separation_and_interpolated_fallback(self):
        bridge = LioBridge(np.eye(4))
        pose = {'level_from_lidar': np.eye(3), 'uav_height_m': 1.2}
        t0 = 2_000_000_000
        # 12 m/s outdoor separation flight at 10 Hz (1.2 m per 0.1 s step) must NOT trigger reset_id
        for idx in range(5):
            bridge.add_odometry(odom(t0 + idx * 100_000_000, idx * 1.2))
        self.assertEqual(bridge.reset_id, 0)
        # Microsecond-shifted cloud stamp pairs via SLERP interpolation
        t_cloud = t0 + 250_000_000
        bridge.add_raw(ScanReference(t_cloud, 5.0, 5, pose))
        bridge.add_cloud(NS(header=header(t_cloud, 'uav1/lidar_link'), width=4))
        sample = bridge.select_scan(5.1)
        self.assertIsNotNone(sample)
        self.assertAlmostEqual(float(sample[1].position[0]), 3.0, places=5)
        # Continuous fallback odometry when deskewed cloud lags by one callback
        fb = bridge.fallback_odometry(t0 + 350_000_000)
        self.assertIsNotNone(fb)
        self.assertAlmostEqual(float(fb.position[0]), 4.2, places=5)

    def test_dataset_recorder_lossless_roundtrip_and_manifest(self):
        rng = np.random.default_rng(42)
        pts5 = rng.normal(size=(128, 5)).astype(np.float32)
        pts5[:, 4] = np.linspace(0.0, 0.1, 128, dtype=np.float32)
        blob = pack_tbin_lz4(pts5)
        restored = unpack_tbin_lz4(blob)
        np.testing.assert_array_equal(restored, pts5)

        with tempfile.TemporaryDirectory() as tmp:
            rec = UavDatasetRecorder(base_dir=tmp, min_free_gb=0.01)
            st = rec.start('20261219_180000_unit', save_images=True)
            self.assertEqual(st['state'], 'recording')
            rec.record_imu(1_000_000_000, 10, (0.01, -0.02, 0.03), (0.0, 0.1, 9.81))
            rec.record_odometry(1_000_000_000, 0, [1.0, 2.0, 0.5], [0.0, 0.0, 0.0, 1.0], [0.2, 0.0, 0.0])
            img = np.zeros((64, 96, 3), dtype=np.uint8)
            rec.record_rgb(img, 1.0, 1.0, [[10, 12, 40, 60, 0.88]], 7.5)
            rec.record_lidar_scan(
                pts5,
                pts5[:, :4],
                1_100_000_000,
                1_100_000_000,
                {'uav_height_m': 1.2, 'imu_valid': True},
                {'valid': True, 'pos_m': [1.0, 2.0, 0.5]},
                {'enabled': True, 'tracks_3d': [], 'raw_3d_boxes': [[1.0, 0.0, 0.8, 0.6, 0.6, 1.7, 0.0, 0.9]]},
                raw_base_ns=1_000_000_000,
            )
            done = rec.stop()
            self.assertEqual(done['frames'], 1)
            self.assertEqual(done['imu_count'], 1)
            self.assertEqual(done['odom_count'], 1)
            self.assertEqual(done['images'], 1)
            sdir = Path(tmp) / '20261219_180000_unit' / 'uav_p450'
            manifest = json.loads((sdir / 'manifest.json').read_text(encoding='utf-8'))
            self.assertEqual(manifest['frames_written'], 1)
            saved_raw = unpack_tbin_lz4((sdir / 'raw_clouds' / '000000.tbin.lz4').read_bytes())
            np.testing.assert_array_equal(saved_raw, pts5)


if __name__ == '__main__':
    unittest.main()
