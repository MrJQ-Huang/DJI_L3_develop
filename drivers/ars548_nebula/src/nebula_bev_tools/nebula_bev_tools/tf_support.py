"""Optional tf2 transformation support for normalized radar records."""

from copy import deepcopy

from rclpy.duration import Duration
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

from nebula_bev_tools.radar_transform import (
    transform_detection,
    transform_object,
)


class RadarTfTransformer:
    """Look up a measured TF and transform normalized radar records."""

    def __init__(self, node, target_frame, timeout_sec):
        self._node = node
        self.target_frame = target_frame
        self._timeout = Duration(seconds=timeout_sec)
        self._buffer = None
        self._listener = None
        if target_frame:
            self._buffer = Buffer()
            self._listener = TransformListener(self._buffer, node)
            node.get_logger().warning(
                f'target_frame={target_frame}: frames are published only '
                'when a tf2 transform is available; calibration validity is '
                'the launch profile responsibility.')
        else:
            node.get_logger().warning(
                'target_frame is empty; BEV remains in the incoming radar '
                'frame because the real vehicle extrinsic is not calibrated.')

    def detections(self, records, header):
        return self._apply(records, header, transform_detection)

    def objects(self, records, header):
        return self._apply(records, header, transform_object)

    def _apply(self, records, header, function):
        if not self.target_frame or header.frame_id == self.target_frame:
            return records, header
        try:
            transform = self._buffer.lookup_transform(
                self.target_frame,
                header.frame_id,
                Time.from_msg(header.stamp),
                timeout=self._timeout,
            )
        except TransformException as error:
            self._node.get_logger().warning(
                f'TF {header.frame_id} -> {self.target_frame} unavailable: '
                f'{error}; frame skipped.',
                throttle_duration_sec=5.0,
            )
            return None
        translation = transform.transform.translation
        rotation = transform.transform.rotation
        translation_xyz = (
            float(translation.x),
            float(translation.y),
            float(translation.z),
        )
        quaternion_xyzw = (
            float(rotation.x),
            float(rotation.y),
            float(rotation.z),
            float(rotation.w),
        )
        transformed = tuple(
            function(
                record,
                self.target_frame,
                translation_xyz,
                quaternion_xyzw,
            )
            for record in records
        )
        output_header = deepcopy(header)
        output_header.frame_id = self.target_frame
        return transformed, output_header
