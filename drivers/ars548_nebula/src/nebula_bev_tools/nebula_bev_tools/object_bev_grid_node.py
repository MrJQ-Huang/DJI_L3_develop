#!/usr/bin/env python3
"""Publish a legacy-compatible occupancy baseline from Nebula radar objects."""

from math import ceil, cos, floor, sin

from continental_msgs.msg import ContinentalArs548ObjectList
from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from nebula_bev_tools.adapters import nebula_object_list
from nebula_bev_tools.tf_support import RadarTfTransformer


class ObjectBevGridNode(Node):
    """Rasterize normalized Nebula object footprints into an OccupancyGrid."""

    def __init__(self):
        super().__init__('nebula_object_bev_grid')
        self._declare_parameters()
        self._read_parameters()
        self._validate_parameters()
        self._tf_transformer = RadarTfTransformer(
            self,
            self._target_frame,
            self._transform_timeout,
        )

        self._width = round(
            (self._x_max - self._x_min) / self._resolution)
        self._height = round(
            (self._y_max - self._y_min) / self._resolution)
        self._publisher = self.create_publisher(
            OccupancyGrid, self._grid_topic, 10)
        self._subscription = self.create_subscription(
            ContinentalArs548ObjectList,
            self._object_topic,
            self._object_list_callback,
            qos_profile_sensor_data,
        )
        self.get_logger().info(
            f'Listening on {self._object_topic}; publishing '
            f'{self._width}x{self._height} OccupancyGrid on '
            f'{self._grid_topic}.')

    def _declare_parameters(self):
        parameters = {
            'object_topic': '/continental_objects',
            'grid_topic': '/radar/nebula/bev_grid',
            'x_min': 0.0,
            'x_max': 80.0,
            'y_min': -30.0,
            'y_max': 30.0,
            'resolution': 0.5,
            'min_existence_probability': 60.0,
            'min_object_length': 0.4,
            'min_object_width': 0.3,
            'rasterize_footprint': True,
            'target_frame': '',
            'transform_timeout_sec': 0.05,
        }
        for name, default in parameters.items():
            self.declare_parameter(name, default)

    def _read_parameters(self):
        def value(name):
            return self.get_parameter(name).value

        self._object_topic = str(value('object_topic'))
        self._grid_topic = str(value('grid_topic'))
        self._x_min = float(value('x_min'))
        self._x_max = float(value('x_max'))
        self._y_min = float(value('y_min'))
        self._y_max = float(value('y_max'))
        self._resolution = float(value('resolution'))
        self._min_probability = (
            float(value('min_existence_probability')) / 100.0)
        self._min_length = float(value('min_object_length'))
        self._min_width = float(value('min_object_width'))
        self._rasterize_footprint = bool(value('rasterize_footprint'))
        self._target_frame = str(value('target_frame'))
        self._transform_timeout = float(value('transform_timeout_sec'))

    def _validate_parameters(self):
        if self._x_max <= self._x_min or self._y_max <= self._y_min:
            raise ValueError(
                'BEV maximum bounds must be greater than minimum bounds.')
        if self._resolution <= 0.0:
            raise ValueError('resolution must be greater than zero.')
        if not 0.0 <= self._min_probability <= 1.0:
            raise ValueError(
                'min_existence_probability must be within [0, 100].')
        if self._transform_timeout < 0.0:
            raise ValueError('transform_timeout_sec cannot be negative.')

    def _object_list_callback(self, message):
        grid = OccupancyGrid()
        transformed = self._tf_transformer.objects(
            nebula_object_list(message), message.header)
        if transformed is None:
            return
        records, header = transformed
        grid.header = header
        grid.header.frame_id = header.frame_id or 'continental'
        grid.info.resolution = self._resolution
        grid.info.width = self._width
        grid.info.height = self._height
        grid.info.origin.position.x = self._x_min
        grid.info.origin.position.y = self._y_min
        grid.info.origin.orientation.w = 1.0
        grid.data = [-1] * (self._width * self._height)

        for radar_object in records:
            if not radar_object.validity.position:
                continue
            probability = radar_object.existence_probability
            if probability is None or probability < self._min_probability:
                continue
            x, y, _ = radar_object.position_xyz
            if not self._inside_bev(x, y):
                continue
            length, width, _ = radar_object.size_lwh
            if (
                self._rasterize_footprint and
                radar_object.validity.size and
                length is not None and width is not None
            ):
                self._mark_footprint(
                    grid.data,
                    x,
                    y,
                    radar_object.orientation_yaw_rad,
                    max(length, self._min_length),
                    max(width, self._min_width),
                )
            else:
                self._set_occupied(grid.data, x, y)

        self._publisher.publish(grid)

    def _mark_footprint(
        self,
        data,
        center_x,
        center_y,
        yaw,
        length,
        width,
    ):
        half_length = length * 0.5
        half_width = width * 0.5
        radius_x = (
            abs(cos(yaw)) * half_length +
            abs(sin(yaw)) * half_width
        )
        radius_y = (
            abs(sin(yaw)) * half_length +
            abs(cos(yaw)) * half_width
        )
        ix_min = max(
            0,
            floor(
                (center_x - radius_x - self._x_min) /
                self._resolution),
        )
        ix_max = min(
            self._width - 1,
            ceil(
                (center_x + radius_x - self._x_min) /
                self._resolution),
        )
        iy_min = max(
            0,
            floor(
                (center_y - radius_y - self._y_min) /
                self._resolution),
        )
        iy_max = min(
            self._height - 1,
            ceil(
                (center_y + radius_y - self._y_min) /
                self._resolution),
        )
        cos_yaw = cos(yaw)
        sin_yaw = sin(yaw)
        for iy in range(iy_min, iy_max + 1):
            cell_y = self._y_min + (iy + 0.5) * self._resolution
            for ix in range(ix_min, ix_max + 1):
                cell_x = self._x_min + (ix + 0.5) * self._resolution
                dx = cell_x - center_x
                dy = cell_y - center_y
                local_x = cos_yaw * dx + sin_yaw * dy
                local_y = -sin_yaw * dx + cos_yaw * dy
                if (
                    abs(local_x) <= half_length and
                    abs(local_y) <= half_width
                ):
                    data[iy * self._width + ix] = 100

    def _set_occupied(self, data, x, y):
        ix = floor((x - self._x_min) / self._resolution)
        iy = floor((y - self._y_min) / self._resolution)
        if 0 <= ix < self._width and 0 <= iy < self._height:
            data[iy * self._width + ix] = 100

    def _inside_bev(self, x, y):
        return (
            self._x_min <= x < self._x_max and
            self._y_min <= y < self._y_max
        )


def main(args=None):
    rclpy.init(args=args)
    node = ObjectBevGridNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
