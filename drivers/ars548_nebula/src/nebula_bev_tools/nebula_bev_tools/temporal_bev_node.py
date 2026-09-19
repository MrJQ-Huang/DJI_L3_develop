#!/usr/bin/env python3
"""Publish persistence and RSTA-BEV Lite GridMaps from single-frame Radar-BEV."""

from dataclasses import dataclass
from math import ceil, cos, floor, isfinite, sin

from continental_msgs.msg import ContinentalArs548ObjectList
from grid_map_msgs.msg import GridMap
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from nebula_bev_tools.adapters import nebula_object_list
from nebula_bev_tools.channel_schema import CHANNEL_ORDER
from nebula_bev_tools.grid_map_utils import decode_grid_map, encode_grid_map
from nebula_bev_tools.temporal_core import TemporalBevProcessor
from nebula_bev_tools.tf_support import RadarTfTransformer


@dataclass
class ObjectTrackState:
    last_seen: float
    consecutive_duration: float


class TemporalBevNode(Node):
    """Add temporal fusion with optional ObjectList ID assistance."""

    def __init__(self):
        super().__init__('nebula_temporal_bev')
        self._declare_parameters()
        self._read_parameters()
        self._validate_parameters()
        self._tf_transformer = RadarTfTransformer(
            self,
            self._target_frame,
            self._transform_timeout,
        )

        self._latest_objects = None
        self._last_used_object_stamp = None
        self._tracks = {}
        self._last_grid_stamp = None
        self._processor = None
        self._persistence_publisher = self.create_publisher(
            GridMap, self._persistence_topic, 10)
        self._rsta_publisher = self.create_publisher(
            GridMap, self._rsta_topic, 10)
        self._visual_publisher = None
        if self._publish_visualization:
            self._visual_publisher = self.create_publisher(
                GridMap, self._rsta_visual_topic, 10)
        self._object_subscription = None
        if self._use_object_persistence:
            self._object_subscription = self.create_subscription(
                ContinentalArs548ObjectList,
                self._object_topic,
                self._object_callback,
                qos_profile_sensor_data,
            )
        self._grid_subscription = self.create_subscription(
            GridMap, self._input_topic, self._grid_callback, 10)
        self.get_logger().info(
            f'Listening on {self._input_topic}; ObjectList persistence='
            f'{self._use_object_persistence}; publishing persistence on '
            f'{self._persistence_topic} and RSTA-BEV Lite on {self._rsta_topic}.')

    def _declare_parameters(self):
        parameters = {
            'input_topic': '/radar/nebula/multi_channel_bev',
            'object_topic': '/continental_objects',
            'persistence_topic': '/radar/nebula/persistence_bev',
            'rsta_topic': '/radar/nebula/rsta_bev',
            'rsta_visual_topic': '/radar/nebula/rsta_bev_visual',
            'publish_visualization': True,
            'use_object_persistence': True,
            'object_sync_tolerance_sec': 0.08,
            'reset_gap_sec': 0.5,
            'persistence_tau_sec': 0.8,
            'rsta_tau_sec': 0.5,
            'object_full_persistence_sec': 1.0,
            'object_max_gap_sec': 0.15,
            'min_object_existence_probability': 60.0,
            'rasterize_object_footprint': True,
            'min_object_length': 0.4,
            'max_object_length': 20.0,
            'min_object_width': 0.3,
            'max_object_width': 8.0,
            'max_compensation_speed_mps': 50.0,
            'minimum_gate': 0.25,
            'minimum_temporal_value': 0.05,
            'confidence_weight': 0.6,
            'rcs_weight': 0.4,
            'rcs_minimum_dbsm': -20.0,
            'rcs_maximum_dbsm': 40.0,
            'enable_velocity_compensation': True,
            'enable_time_decay': True,
            'enable_confidence_gate': True,
            'enable_rcs_gate': True,
            'target_frame': '',
            'transform_timeout_sec': 0.05,
        }
        for name, default in parameters.items():
            self.declare_parameter(name, default)

    def _read_parameters(self):
        def value(name):
            return self.get_parameter(name).value

        self._input_topic = str(value('input_topic'))
        self._object_topic = str(value('object_topic'))
        self._persistence_topic = str(value('persistence_topic'))
        self._rsta_topic = str(value('rsta_topic'))
        self._rsta_visual_topic = str(value('rsta_visual_topic'))
        self._publish_visualization = bool(value('publish_visualization'))
        self._use_object_persistence = bool(value('use_object_persistence'))
        self._object_sync_tolerance = float(value('object_sync_tolerance_sec'))
        self._reset_gap = float(value('reset_gap_sec'))
        self._persistence_tau = float(value('persistence_tau_sec'))
        self._rsta_tau = float(value('rsta_tau_sec'))
        self._object_full_persistence = float(value('object_full_persistence_sec'))
        self._object_max_gap = float(value('object_max_gap_sec'))
        self._min_object_probability = float(
            value('min_object_existence_probability'))
        self._rasterize_object_footprint = bool(
            value('rasterize_object_footprint'))
        self._min_object_length = float(value('min_object_length'))
        self._max_object_length = float(value('max_object_length'))
        self._min_object_width = float(value('min_object_width'))
        self._max_object_width = float(value('max_object_width'))
        self._max_compensation_speed = float(value('max_compensation_speed_mps'))
        self._minimum_gate = float(value('minimum_gate'))
        self._minimum_temporal_value = float(value('minimum_temporal_value'))
        self._confidence_weight = float(value('confidence_weight'))
        self._rcs_weight = float(value('rcs_weight'))
        self._rcs_minimum = float(value('rcs_minimum_dbsm'))
        self._rcs_maximum = float(value('rcs_maximum_dbsm'))
        self._enable_velocity_compensation = bool(
            value('enable_velocity_compensation'))
        self._enable_time_decay = bool(value('enable_time_decay'))
        self._enable_confidence_gate = bool(value('enable_confidence_gate'))
        self._enable_rcs_gate = bool(value('enable_rcs_gate'))
        self._target_frame = str(value('target_frame'))
        self._transform_timeout = float(value('transform_timeout_sec'))

    def _validate_parameters(self):
        positive = {
            'reset_gap_sec': self._reset_gap,
            'persistence_tau_sec': self._persistence_tau,
            'rsta_tau_sec': self._rsta_tau,
            'object_full_persistence_sec': self._object_full_persistence,
            'object_max_gap_sec': self._object_max_gap,
            'max_compensation_speed_mps': self._max_compensation_speed,
        }
        for name, value in positive.items():
            if value <= 0.0:
                raise ValueError(f'{name} must be greater than zero.')
        if not 0.0 <= self._minimum_gate <= 1.0:
            raise ValueError('minimum_gate must be within [0, 1].')
        if not 0.0 <= self._minimum_temporal_value < 1.0:
            raise ValueError('minimum_temporal_value must be within [0, 1).')
        if self._confidence_weight < 0.0 or self._rcs_weight < 0.0:
            raise ValueError('Gate weights cannot be negative.')
        if self._rcs_maximum <= self._rcs_minimum:
            raise ValueError('rcs_maximum_dbsm must exceed rcs_minimum_dbsm.')
        if self._transform_timeout < 0.0:
            raise ValueError('transform_timeout_sec cannot be negative.')

    @staticmethod
    def _stamp_seconds(message):
        return message.header.stamp.sec + message.header.stamp.nanosec * 1e-9

    @staticmethod
    def _stamp_key(message):
        return message.header.stamp.sec, message.header.stamp.nanosec

    def _object_callback(self, message):
        self._latest_objects = self._tf_transformer.objects(
            nebula_object_list(message), message.header)

    def _grid_callback(self, message):
        try:
            layers = decode_grid_map(message, CHANNEL_ORDER)
        except ValueError as error:
            self.get_logger().error(str(error), throttle_duration_sec=5.0)
            return
        stamp = self._stamp_seconds(message)
        if self._last_grid_stamp is None:
            delta_time = 0.0
        else:
            delta_time = stamp - self._last_grid_stamp
        if delta_time < 0.0 or delta_time > self._reset_gap:
            self._reset_state()
            delta_time = 0.0
        self._last_grid_stamp = stamp

        if self._processor is None:
            self._processor = self._make_processor(message.info.resolution)
        object_grid = self._object_persistence_grid(message, stamp, layers['occupancy'].shape)
        persistence, rsta_occupancy = self._processor.update(
            layers, delta_time, object_grid)

        persistence_layers = {name: values for name, values in layers.items()}
        persistence_layers['persistence'] = persistence
        rsta_layers = {name: values for name, values in layers.items()}
        rsta_layers['occupancy'] = rsta_occupancy
        rsta_layers['persistence'] = persistence
        self._persistence_publisher.publish(
            encode_grid_map(message, persistence_layers))
        rsta_message = encode_grid_map(message, rsta_layers)
        self._rsta_publisher.publish(rsta_message)
        if self._visual_publisher is not None:
            self._visual_publisher.publish(
                encode_grid_map(message, self._visual_layers(rsta_layers)))

    def _make_processor(self, resolution):
        return TemporalBevProcessor(
            resolution=float(resolution),
            persistence_tau=self._persistence_tau,
            rsta_tau=self._rsta_tau,
            max_compensation_speed=self._max_compensation_speed,
            minimum_gate=self._minimum_gate,
            confidence_weight=self._confidence_weight,
            rcs_weight=self._rcs_weight,
            rcs_minimum=self._rcs_minimum,
            rcs_maximum=self._rcs_maximum,
            minimum_temporal_value=self._minimum_temporal_value,
            enable_velocity_compensation=self._enable_velocity_compensation,
            enable_time_decay=self._enable_time_decay,
            enable_confidence_gate=self._enable_confidence_gate,
            enable_rcs_gate=self._enable_rcs_gate,
        )

    def _reset_state(self):
        if self._processor is not None:
            self._processor.reset()
        self._tracks.clear()
        self._last_used_object_stamp = None

    def _object_persistence_grid(self, grid_message, grid_stamp, shape):
        output = np.zeros(shape, dtype=np.float32)
        if not self._use_object_persistence:
            return output
        normalized = self._latest_objects
        if normalized is None:
            return output
        records, header = normalized
        if header.frame_id != grid_message.header.frame_id:
            self.get_logger().warning(
                f'Object frame={header.frame_id} differs from GridMap '
                f'frame={grid_message.header.frame_id}; object persistence '
                'skipped.',
                throttle_duration_sec=5.0,
            )
            return output
        object_stamp = (
            header.stamp.sec + header.stamp.nanosec * 1e-9)
        if abs(grid_stamp - object_stamp) > self._object_sync_tolerance:
            return output
        stamp_key = (header.stamp.sec, header.stamp.nanosec)
        if stamp_key == self._last_used_object_stamp:
            return output
        self._last_used_object_stamp = stamp_key

        for radar_object in records:
            if not radar_object.validity.position:
                continue
            probability = radar_object.existence_probability
            if (
                probability is None or
                probability * 100.0 < self._min_object_probability
            ):
                continue
            x, y, _ = radar_object.position_xyz
            yaw = radar_object.orientation_yaw_rad
            if not all(isfinite(value) for value in (x, y, yaw)):
                continue
            object_id = radar_object.object_id
            state = self._tracks.get(object_id)
            if state is None or object_stamp - state.last_seen > self._object_max_gap:
                duration = 0.0
            else:
                duration = state.consecutive_duration + max(
                    object_stamp - state.last_seen, 0.0)
            self._tracks[object_id] = ObjectTrackState(object_stamp, duration)
            score = min(duration / self._object_full_persistence, 1.0)
            for row, column in self._object_cells(
                    grid_message, shape, radar_object, x, y, yaw):
                output[row, column] = max(output[row, column], score)

        expired = [
            object_id for object_id, state in self._tracks.items()
            if object_stamp - state.last_seen > self._object_max_gap
        ]
        for object_id in expired:
            del self._tracks[object_id]
        return output

    def _object_cells(
        self,
        message,
        shape,
        radar_object,
        center_x,
        center_y,
        yaw,
    ):
        resolution = float(message.info.resolution)
        x_min = message.info.pose.position.x - message.info.length_x * 0.5
        y_min = message.info.pose.position.y - message.info.length_y * 0.5
        x_max = x_min + message.info.length_x
        y_max = y_min + message.info.length_y

        def buffer_index(x, y):
            if not (x_min <= x < x_max and y_min <= y < y_max):
                return None
            x_index = floor((x - x_min) / resolution)
            y_index = floor((y - y_min) / resolution)
            return shape[0] - 1 - x_index, shape[1] - 1 - y_index

        center = buffer_index(center_x, center_y)
        if center is None or not self._rasterize_object_footprint:
            return [] if center is None else [center]
        length, width, _ = radar_object.size_lwh
        length = min(
            max(
                length if length is not None else 0.0,
                self._min_object_length,
            ),
            self._max_object_length,
        )
        width = min(
            max(
                width if width is not None else 0.0,
                self._min_object_width,
            ),
            self._max_object_width,
        )
        half_length = length * 0.5
        half_width = width * 0.5
        radius_x = abs(cos(yaw)) * half_length + abs(sin(yaw)) * half_width
        radius_y = abs(sin(yaw)) * half_length + abs(cos(yaw)) * half_width
        ix_min = max(0, floor((center_x - radius_x - x_min) / resolution))
        ix_max = min(shape[0] - 1, ceil(
            (center_x + radius_x - x_min) / resolution))
        iy_min = max(0, floor((center_y - radius_y - y_min) / resolution))
        iy_max = min(shape[1] - 1, ceil(
            (center_y + radius_y - y_min) / resolution))
        cos_yaw = cos(yaw)
        sin_yaw = sin(yaw)
        cells = []
        for x_index in range(ix_min, ix_max + 1):
            cell_x = x_min + (x_index + 0.5) * resolution
            for y_index in range(iy_min, iy_max + 1):
                cell_y = y_min + (y_index + 0.5) * resolution
                dx = cell_x - center_x
                dy = cell_y - center_y
                local_x = cos_yaw * dx + sin_yaw * dy
                local_y = -sin_yaw * dx + cos_yaw * dy
                if abs(local_x) <= half_length and abs(local_y) <= half_width:
                    cells.append((
                        shape[0] - 1 - x_index,
                        shape[1] - 1 - y_index))
        return cells or [center]

    @staticmethod
    def _visual_layers(layers):
        output = {name: values.copy() for name, values in layers.items()}
        active = np.maximum(output['occupancy'], output['persistence']) > 0.0
        for name in output:
            if name == 'rcs':
                continue
            output[name][~active] = np.nan
        output['rcs'][~np.isfinite(output['rcs'])] = np.nan
        return output


def main(args=None):
    rclpy.init(args=args)
    node = TemporalBevNode()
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
