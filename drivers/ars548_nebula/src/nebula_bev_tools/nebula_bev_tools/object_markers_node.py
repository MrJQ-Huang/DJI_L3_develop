#!/usr/bin/env python3
"""Publish normalized Nebula ARS548 objects as RViz markers."""

from math import cos, sin

from continental_msgs.msg import ContinentalArs548ObjectList
from geometry_msgs.msg import Point
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from visualization_msgs.msg import Marker, MarkerArray

from nebula_bev_tools.adapters import nebula_object_list
from nebula_bev_tools.tf_support import RadarTfTransformer


class ObjectMarkersNode(Node):
    """Convert Nebula objects to boxes, velocity arrows, and labels."""

    def __init__(self):
        super().__init__('nebula_object_markers')
        self._declare_parameters()
        self._read_parameters()
        self._tf_transformer = RadarTfTransformer(
            self,
            self._target_frame,
            self._transform_timeout,
        )
        self._publisher = self.create_publisher(
            MarkerArray, self._marker_topic, 10)
        self._subscription = self.create_subscription(
            ContinentalArs548ObjectList,
            self._object_topic,
            self._object_list_callback,
            qos_profile_sensor_data,
        )
        self.get_logger().info(
            f'Listening on {self._object_topic}; publishing RViz markers '
            f'on {self._marker_topic}.')

    def _declare_parameters(self):
        parameters = {
            'object_topic': '/continental_objects',
            'marker_topic': '/radar/nebula/bev_markers',
            'min_existence_probability': 60.0,
            'min_class_probability': 50.0,
            'allowed_classes': [
                'car', 'truck', 'motorcycle', 'bicycle', 'pedestrian'],
            'x_min': 0.0,
            'x_max': 80.0,
            'y_min': -30.0,
            'y_max': 30.0,
            'default_object_height': 1.2,
            'min_object_length': 0.4,
            'min_object_width': 0.3,
            'velocity_scale': 1.0,
            'marker_lifetime_sec': 0.25,
            'target_frame': '',
            'transform_timeout_sec': 0.05,
        }
        for name, default in parameters.items():
            self.declare_parameter(name, default)

    def _read_parameters(self):
        def value(name):
            return self.get_parameter(name).value

        self._object_topic = str(value('object_topic'))
        self._marker_topic = str(value('marker_topic'))
        self._min_probability = (
            float(value('min_existence_probability')) / 100.0)
        self._min_class_probability = (
            float(value('min_class_probability')) / 100.0)
        self._allowed_classes = set(value('allowed_classes'))
        self._x_min = float(value('x_min'))
        self._x_max = float(value('x_max'))
        self._y_min = float(value('y_min'))
        self._y_max = float(value('y_max'))
        self._default_height = float(value('default_object_height'))
        self._min_length = float(value('min_object_length'))
        self._min_width = float(value('min_object_width'))
        self._velocity_scale = float(value('velocity_scale'))
        self._lifetime_sec = float(value('marker_lifetime_sec'))
        self._target_frame = str(value('target_frame'))
        self._transform_timeout = float(value('transform_timeout_sec'))

    def _object_list_callback(self, message):
        transformed = self._tf_transformer.objects(
            nebula_object_list(message), message.header)
        if transformed is None:
            return
        records, header = transformed
        markers = MarkerArray()
        delete_all = Marker()
        delete_all.action = Marker.DELETEALL
        markers.markers.append(delete_all)

        for index, radar_object in enumerate(records):
            classification = self._display_classification(radar_object)
            if classification is None:
                continue
            markers.markers.extend(
                self._object_markers(
                    header, radar_object, index, classification))

        self._publisher.publish(markers)

    def _display_classification(self, radar_object):
        probability = radar_object.existence_probability
        if (
            not radar_object.validity.position or
            probability is None or
            probability < self._min_probability
        ):
            return None
        x, y, _ = radar_object.position_xyz
        if not (
            self._x_min <= x <= self._x_max and
            self._y_min <= y <= self._y_max
        ):
            return None
        probabilities = dict(radar_object.classification_probabilities)
        class_name = max(probabilities, key=probabilities.get)
        class_probability = float(probabilities[class_name])
        if (
            class_name not in self._allowed_classes or
            class_probability < self._min_class_probability
        ):
            return None
        return class_name, class_probability

    def _object_markers(self, header, radar_object, index, classification):
        frame_id = header.frame_id or 'continental'
        base_id = index * 3
        lifetime = self._marker_lifetime()
        x, y, z = radar_object.position_xyz
        yaw = radar_object.orientation_yaw_rad
        length, width, _ = radar_object.size_lwh
        length = max(
            length if length is not None else 0.0,
            self._min_length,
        )
        width = max(
            width if width is not None else 0.0,
            self._min_width,
        )

        box = Marker()
        box.header = header
        box.header.frame_id = frame_id
        box.ns = 'nebula_ars548_objects'
        box.id = base_id
        box.type = Marker.CUBE
        box.action = Marker.ADD
        box.pose.position.x = x
        box.pose.position.y = y
        box.pose.position.z = z
        box.pose.orientation.z = sin(yaw * 0.5)
        box.pose.orientation.w = cos(yaw * 0.5)
        box.scale.x = length
        box.scale.y = width
        box.scale.z = self._default_height
        box.color.r = 1.0
        box.color.g = 0.05
        box.color.b = 0.05
        box.color.a = 0.65
        box.lifetime = lifetime

        velocity_x, velocity_y = radar_object.relative_velocity_xy
        if not radar_object.validity.relative_velocity:
            velocity_x, velocity_y = 0.0, 0.0
        arrow = Marker()
        arrow.header = header
        arrow.header.frame_id = frame_id
        arrow.ns = 'nebula_ars548_objects'
        arrow.id = base_id + 1
        arrow.type = Marker.ARROW
        arrow.action = Marker.ADD
        start = Point(x=x, y=y, z=z + self._default_height * 0.5)
        end = Point(
            x=x + velocity_x * self._velocity_scale,
            y=y + velocity_y * self._velocity_scale,
            z=start.z,
        )
        arrow.points = [start, end]
        arrow.scale.x = 0.08
        arrow.scale.y = 0.16
        arrow.scale.z = 0.20
        arrow.color.r = 1.0
        arrow.color.g = 0.85
        arrow.color.a = 1.0
        arrow.lifetime = lifetime

        speed = (velocity_x ** 2 + velocity_y ** 2) ** 0.5
        class_name, class_probability = classification
        label = Marker()
        label.header = header
        label.header.frame_id = frame_id
        label.ns = 'nebula_ars548_objects'
        label.id = base_id + 2
        label.type = Marker.TEXT_VIEW_FACING
        label.action = Marker.ADD
        label.pose.position.x = x
        label.pose.position.y = y
        label.pose.position.z = z + self._default_height + 0.25
        label.pose.orientation.w = 1.0
        label.scale.z = 0.45
        label.color.r = 1.0
        label.color.g = 1.0
        label.color.b = 1.0
        label.color.a = 1.0
        label.text = (
            f'{class_name} ID {radar_object.object_id}  '
            f'v={speed:.1f} m/s\n'
            f'exist={radar_object.existence_probability * 100.0:.0f}%  '
            f'class={class_probability * 100.0:.0f}%'
        )
        label.lifetime = lifetime
        return [box, arrow, label]

    def _marker_lifetime(self):
        seconds = int(self._lifetime_sec)
        nanoseconds = int(
            (self._lifetime_sec - seconds) * 1_000_000_000)
        return rclpy.duration.Duration(
            seconds=seconds,
            nanoseconds=nanoseconds,
        ).to_msg()


def main(args=None):
    rclpy.init(args=args)
    node = ObjectMarkersNode()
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
