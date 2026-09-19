#!/usr/bin/env python3
"""Publish a configurable single-frame multi-channel BEV for ARS548 data."""

from copy import deepcopy

from grid_map_msgs.msg import GridMap
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from nebula_bev_tools.adapters import (
    nebula_detection_list,
    nebula_object_list,
)
from nebula_bev_tools.channel_schema import CHANNEL_ORDER
from nebula_bev_tools.grid_map_utils import encode_multi_array
from nebula_bev_tools.multi_channel_bev_core import (
    BevRasterizer,
    BevRasterizerConfig,
    visualization_layers,
)
from nebula_bev_tools.tf_support import RadarTfTransformer


class MultiChannelBevNode(Node):
    """Rasterize detections, optionally assisted by synchronized tracked objects."""

    LAYERS = CHANNEL_ORDER

    def __init__(self):
        super().__init__('ars548_multi_channel_bev')
        self._declare_parameters()
        self._read_parameters()
        self._validate_parameters()
        self._tf_transformer = RadarTfTransformer(
            self,
            self._target_frame,
            self._transform_timeout,
        )
        self._rasterizer = BevRasterizer(self._rasterizer_config())
        self._size_x = self._rasterizer.size_x
        self._size_y = self._rasterizer.size_y

        self._latest_detection = None
        self._latest_object = None
        self._last_pair = None
        self._last_detection_stamp = None
        self._publisher = self.create_publisher(
            GridMap, self._grid_map_topic, 10)
        self._visualization_publisher = None
        if self._publish_visualization_grid_map:
            self._visualization_publisher = self.create_publisher(
                GridMap, self._visualization_grid_map_topic, 10)
        detection_type, object_type, qos = self._configure_adapter()
        self._detection_subscription = self.create_subscription(
            detection_type,
            self._detection_topic,
            self._detection_callback,
            qos,
        )
        self._object_subscription = None
        if self._input_mode == 'object_assisted':
            self._object_subscription = self.create_subscription(
                object_type,
                self._object_topic,
                self._object_callback,
                qos,
            )

        self.get_logger().info(
            f'Nebula input mode={self._input_mode}; '
            f'listening on {self._detection_topic}' +
            (f' and {self._object_topic}; ' if self._object_subscription else '; ') +
            f'publishing {self._size_x}x{self._size_y} GridMap with '
            f'{len(self.LAYERS)} layers on {self._grid_map_topic}.')
        if self._visualization_publisher is not None:
            self.get_logger().info(
                f'Publishing NaN-background heatmap layers on '
                f'{self._visualization_grid_map_topic}.')

    def _declare_parameters(self):
        parameters = {
            'input_mode': 'detection_only',
            'detection_topic': '/continental_detections',
            'object_topic': '/continental_objects',
            'grid_map_topic': '/radar/nebula/multi_channel_bev',
            'visualization_grid_map_topic': '/radar/nebula/multi_channel_bev_visual',
            'publish_visualization_grid_map': True,
            'x_min': 0.0,
            'x_max': 80.0,
            'y_min': -30.0,
            'y_max': 30.0,
            'resolution': 0.5,
            'sync_tolerance_sec': 0.08,
            'require_valid_detection': True,
            'min_detection_ppv': 0.0,
            'min_object_existence_probability': 60.0,
            'apply_alignment_correction': True,
            'detection_count_saturation': 5.0,
            'rcs_aggregation': 'max',
            'rasterize_object_footprint': True,
            'min_object_length': 0.4,
            'max_object_length': 20.0,
            'min_object_width': 0.3,
            'max_object_width': 8.0,
            'object_velocity_source': 'relative',
            'target_frame': '',
            'transform_timeout_sec': 0.05,
        }
        for name, default in parameters.items():
            self.declare_parameter(name, default)

    def _read_parameters(self):
        def value(name):
            return self.get_parameter(name).value

        self._input_mode = str(value('input_mode')).lower()
        self._detection_topic = str(value('detection_topic'))
        self._object_topic = str(value('object_topic'))
        self._grid_map_topic = str(value('grid_map_topic'))
        self._visualization_grid_map_topic = str(
            value('visualization_grid_map_topic'))
        self._publish_visualization_grid_map = bool(
            value('publish_visualization_grid_map'))
        self._x_min = float(value('x_min'))
        self._x_max = float(value('x_max'))
        self._y_min = float(value('y_min'))
        self._y_max = float(value('y_max'))
        self._resolution = float(value('resolution'))
        self._sync_tolerance = float(value('sync_tolerance_sec'))
        self._require_valid_detection = bool(value('require_valid_detection'))
        self._min_detection_ppv = float(value('min_detection_ppv'))
        self._min_object_probability = float(value('min_object_existence_probability'))
        self._apply_alignment_correction = bool(value('apply_alignment_correction'))
        self._detection_count_saturation = float(value('detection_count_saturation'))
        self._rcs_aggregation = str(value('rcs_aggregation')).lower()
        self._rasterize_object_footprint = bool(value('rasterize_object_footprint'))
        self._min_object_length = float(value('min_object_length'))
        self._max_object_length = float(value('max_object_length'))
        self._min_object_width = float(value('min_object_width'))
        self._max_object_width = float(value('max_object_width'))
        self._object_velocity_source = str(value('object_velocity_source')).lower()
        self._target_frame = str(value('target_frame'))
        self._transform_timeout = float(value('transform_timeout_sec'))

    def _validate_parameters(self):
        if self._input_mode not in ('detection_only', 'object_assisted'):
            raise ValueError(
                "input_mode must be 'detection_only' or 'object_assisted'.")
        if self._x_max <= self._x_min or self._y_max <= self._y_min:
            raise ValueError('BEV maximum bounds must be greater than minimum bounds.')
        if self._resolution <= 0.0:
            raise ValueError('resolution must be greater than zero.')
        if self._sync_tolerance < 0.0:
            raise ValueError('sync_tolerance_sec cannot be negative.')
        if self._detection_count_saturation <= 0.0:
            raise ValueError('detection_count_saturation must be greater than zero.')
        if self._rcs_aggregation not in ('max', 'mean'):
            raise ValueError("rcs_aggregation must be 'max' or 'mean'.")
        if self._object_velocity_source not in ('relative', 'absolute'):
            raise ValueError("object_velocity_source must be 'relative' or 'absolute'.")
        if self._min_object_length <= 0.0 or self._min_object_width <= 0.0:
            raise ValueError('Minimum object dimensions must be greater than zero.')
        if (self._max_object_length < self._min_object_length or
                self._max_object_width < self._min_object_width):
            raise ValueError('Maximum object dimensions must not be below minimum dimensions.')
        if self._transform_timeout < 0.0:
            raise ValueError('transform_timeout_sec cannot be negative.')

    def _rasterizer_config(self):
        return BevRasterizerConfig(
            x_min=self._x_min,
            x_max=self._x_max,
            y_min=self._y_min,
            y_max=self._y_max,
            resolution=self._resolution,
            require_valid_detection=self._require_valid_detection,
            min_detection_confidence=self._min_detection_ppv / 100.0,
            min_object_existence_probability=(
                self._min_object_probability / 100.0),
            detection_count_saturation=self._detection_count_saturation,
            rcs_aggregation=self._rcs_aggregation,
            rasterize_object_footprint=self._rasterize_object_footprint,
            min_object_length=self._min_object_length,
            max_object_length=self._max_object_length,
            min_object_width=self._min_object_width,
            max_object_width=self._max_object_width,
            object_velocity_source=self._object_velocity_source,
        )

    def _configure_adapter(self):
        from continental_msgs.msg import (
            ContinentalArs548DetectionList,
            ContinentalArs548ObjectList,
        )

        self._detection_adapter = nebula_detection_list
        self._object_adapter = nebula_object_list
        return (
            ContinentalArs548DetectionList,
            ContinentalArs548ObjectList,
            qos_profile_sensor_data,
        )

    @staticmethod
    def _stamp_seconds(header):
        return header.stamp.sec + header.stamp.nanosec * 1e-9

    @staticmethod
    def _stamp_key(header):
        return header.stamp.sec, header.stamp.nanosec

    def _detection_callback(self, message):
        records = self._detection_adapter(
            message,
            apply_alignment_correction=self._apply_alignment_correction,
        )
        transformed = self._tf_transformer.detections(
            records, message.header)
        if transformed is None:
            return
        records, header = transformed
        normalized = (records, header)
        if self._input_mode == 'detection_only':
            stamp = self._stamp_key(header)
            if stamp == self._last_detection_stamp:
                return
            self._last_detection_stamp = stamp
            self._publish(records, (), header)
            return
        self._latest_detection = normalized
        self._try_publish()

    def _object_callback(self, message):
        transformed = self._tf_transformer.objects(
            self._object_adapter(message), message.header)
        if transformed is None:
            return
        self._latest_object = transformed
        self._try_publish()

    def _try_publish(self):
        if self._latest_detection is None or self._latest_object is None:
            return
        detections, detection_header = self._latest_detection
        objects, object_header = self._latest_object
        detection_frame = detection_header.frame_id
        object_frame = object_header.frame_id
        if detection_frame and object_frame and detection_frame != object_frame:
            self.get_logger().warning(
                f'Frame mismatch: DetectionList={detection_frame}, '
                f'ObjectList={object_frame}; pair skipped.',
                throttle_duration_sec=5.0)
            return
        time_difference = abs(
            self._stamp_seconds(detection_header) -
            self._stamp_seconds(object_header))
        if time_difference > self._sync_tolerance:
            return
        pair = (
            self._stamp_key(detection_header),
            self._stamp_key(object_header),
        )
        if (self._last_pair is not None and
                (pair[0] == self._last_pair[0] or
                 pair[1] == self._last_pair[1])):
            return
        self._last_pair = pair
        self._publish(detections, objects, detection_header)

    def _publish(self, detections, objects, header):
        message, layers = self._build_grid_map(
            detections, objects, header)
        self._publisher.publish(message)
        if self._visualization_publisher is not None:
            display_layers = visualization_layers(layers)
            self._visualization_publisher.publish(
                self._to_message(header, display_layers))

    def _build_grid_map(self, detections, objects, header):
        layers = self._rasterizer.build(detections, objects)
        return self._to_message(header, layers), layers

    def _to_message(self, header, layers):
        message = GridMap()
        message.header = deepcopy(header)
        message.header.frame_id = header.frame_id or 'continental'
        message.info.resolution = self._resolution
        message.info.length_x = self._size_x * self._resolution
        message.info.length_y = self._size_y * self._resolution
        message.info.pose.position.x = (self._x_min + self._x_max) * 0.5
        message.info.pose.position.y = (self._y_min + self._y_max) * 0.5
        message.info.pose.orientation.w = 1.0
        message.layers = list(self.LAYERS)
        message.basic_layers = ['occupancy']
        message.data = [
            encode_multi_array(layers[name]) for name in self.LAYERS
        ]
        message.outer_start_index = 0
        message.inner_start_index = 0
        return message


def main(args=None):
    rclpy.init(args=args)
    node = MultiChannelBevNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except RuntimeError:
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
