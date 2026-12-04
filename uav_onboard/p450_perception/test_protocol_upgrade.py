import time
from types import SimpleNamespace
import unittest
from array import array

import numpy as np
from rclpy.serialization import serialize_message
from sensor_msgs.msg import CompressedImage, PointCloud2, PointField

from fusion_tracker import load_extrinsics
from settings import Settings
from viewer import Viewer

from protocol import (POINTS, RGB, compress_cloud, decompress_cloud, encode, frames,
                      pack_cloud, pack_rgb, unpack_cloud, unpack_rgb)


class WireProtocolTest(unittest.TestCase):
    def test_incremental_frames_keep_column_lz4_exact(self):
        view = np.arange(48, dtype='<f4').tobytes()
        cloud = PointCloud2(height=1, width=12, point_step=16, row_step=192,
                            fields=[PointField(name='x', datatype=PointField.FLOAT32, count=1)],
                            data=array('B', view))
        scene = {'pose': {'uav_height_m': 0.8}, 'tracks_3d': [{'id': 4, 'source': 'fused'}]}
        encoded = encode(POINTS, pack_cloud(compress_cloud(cloud), scene))
        read_buffer = bytearray(encoded[:8])
        self.assertEqual(list(frames(read_buffer)), [])
        read_buffer.extend(encoded[8:-4])
        self.assertEqual(list(frames(read_buffer)), [])
        read_buffer.extend(encoded[-4:])
        [(channel, payload)] = frames(read_buffer)
        packet, metadata = unpack_cloud(payload)
        actual = decompress_cloud(packet)
        self.assertEqual(channel, POINTS)
        self.assertEqual(metadata, scene)
        self.assertEqual(actual, cloud)
        self.assertEqual(actual.data.tobytes(), view)

    def test_clean_rgb_and_legacy_cdr(self):
        compressed = CompressedImage(format='jpeg', data=array('B', [255, 216, 255, 217]))
        cdr = serialize_message(compressed)
        metadata = {'boxes_2d': [[1, 2, 3, 4, 0.95, -1]]}
        [(channel, payload)] = frames(bytearray(encode(RGB, pack_rgb(cdr, metadata))))
        self.assertEqual(channel, RGB)
        self.assertEqual(unpack_rgb(payload), (cdr, metadata))
        self.assertEqual(unpack_rgb(cdr), (cdr, {}))

    def test_rgb_layers_and_empty_depth_projection(self):
        viewer = Viewer.__new__(Viewer)
        viewer.overlay = {'yolo': True, 'projection': True, 'depth': True}
        viewer.camera = SimpleNamespace(k=[300, 0, 320, 0, 300, 240, 0, 0, 1], d=[],
                                        width=640, height=480)
        viewer.extrinsics = load_extrinsics()
        xyz = np.array([[-1., 0., .5, 22.]], dtype='<f4')
        cloud = PointCloud2(height=1, width=1, point_step=16, row_step=16, data=array('B', xyz.tobytes()))
        scene = {'stamp_s': 7., 'pose': {'level_from_lidar': np.eye(3), 'uav_height_m': .5},
                 'tracks_3d': [{'id': 3, 'source': 'fused',
                                'box': [2., 0., .85, .65, .65, 1.7, 0., .9]}]}
        viewer.clouds = [(cloud, scene, time.monotonic())]
        image = np.zeros((480, 640, 3), dtype=np.uint8)
        viewer.annotate(image, {'stamp_s': 7., 'boxes_2d': [[200, 100, 400, 400, .9, -1]]})
        self.assertGreater(np.count_nonzero(image), 100)
        viewer.overlay = dict.fromkeys(viewer.overlay, False)
        image.fill(0)
        viewer.annotate(image, {'stamp_s': 7., 'boxes_2d': [[200, 100, 400, 400, .9, -1]]})
        self.assertFalse(image.any())

    def test_control_validates_before_applying(self):
        original = Settings(extrinsics=load_extrinsics())
        self.assertIsNone(original.update({'ceiling_z': None}).ceiling_z)
        self.assertEqual(original.update({'sweeps': 5}).sweeps, 5)
        with self.assertRaises(ValueError):
            original.update({'enabled': True, 'sweeps': 6})
        self.assertFalse(original.enabled)


if __name__ == '__main__':
    unittest.main()
