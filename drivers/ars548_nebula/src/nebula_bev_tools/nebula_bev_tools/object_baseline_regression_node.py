#!/usr/bin/env python3
"""Validate Nebula ObjectList BEV outputs during deterministic bag replay."""

from datetime import datetime, timezone
import json
from pathlib import Path
import sys

from continental_msgs.msg import ContinentalArs548ObjectList
from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from visualization_msgs.msg import Marker, MarkerArray


class NebulaObjectRegressionNode(Node):
    """Collect input/output counts and terminate with a machine-readable verdict."""

    def __init__(self):
        super().__init__('nebula_object_regression')
        self._declare_parameters()
        self._read_parameters()

        self._input_count = 0
        self._grid_count = 0
        self._marker_count = 0
        self._occupied_grid_count = 0
        self._nonempty_marker_count = 0
        self._errors = []
        self._finished = False
        self.passed = False

        self.create_subscription(
            ContinentalArs548ObjectList,
            self._object_topic,
            self._object_callback,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            OccupancyGrid, self._grid_topic, self._grid_callback, 10)
        self.create_subscription(
            MarkerArray, self._marker_topic, self._marker_callback, 10)
        self._timeout_timer = self.create_timer(
            self._timeout_sec, self._timeout_callback)
        self.get_logger().info(
            f'Validating {self._target_messages} ObjectList frames from '
            f'{self._object_topic}.')

    def _declare_parameters(self):
        parameters = {
            'object_topic': '/continental_objects',
            'grid_topic': '/radar/nebula/bev_grid',
            'marker_topic': '/radar/nebula/bev_markers',
            'output_path': '/tmp/nebula_object_regression.json',
            'target_messages': 100,
            'minimum_output_ratio': 0.9,
            'expected_frame_id': 'continental',
            'expected_grid_width': 160,
            'expected_grid_height': 120,
            'expected_grid_resolution': 0.5,
            'timeout_sec': 20.0,
        }
        for name, default in parameters.items():
            self.declare_parameter(name, default)

    def _read_parameters(self):
        def value(name):
            return self.get_parameter(name).value

        self._object_topic = str(value('object_topic'))
        self._grid_topic = str(value('grid_topic'))
        self._marker_topic = str(value('marker_topic'))
        self._output_path = Path(str(value('output_path'))).expanduser()
        self._target_messages = int(value('target_messages'))
        self._minimum_output_ratio = float(value('minimum_output_ratio'))
        self._expected_frame = str(value('expected_frame_id'))
        self._expected_width = int(value('expected_grid_width'))
        self._expected_height = int(value('expected_grid_height'))
        self._expected_resolution = float(value('expected_grid_resolution'))
        self._timeout_sec = float(value('timeout_sec'))
        if self._target_messages <= 0:
            raise ValueError('target_messages must be greater than zero.')
        if not 0.0 < self._minimum_output_ratio <= 1.0:
            raise ValueError('minimum_output_ratio must be within (0, 1].')

    def _object_callback(self, message):
        self._input_count += 1
        frame = message.header.frame_id or 'continental'
        if frame != self._expected_frame:
            self._record_error(
                f'ObjectList frame_id={frame}, '
                f'expected {self._expected_frame}.')
        self._try_finish()

    def _grid_callback(self, message):
        self._grid_count += 1
        frame = message.header.frame_id or 'continental'
        if frame != self._expected_frame:
            self._record_error(
                f'OccupancyGrid frame_id={frame}, expected {self._expected_frame}.')
        if int(message.info.width) != self._expected_width:
            self._record_error(
                f'Grid width={message.info.width}, expected {self._expected_width}.')
        if int(message.info.height) != self._expected_height:
            self._record_error(
                f'Grid height={message.info.height}, expected {self._expected_height}.')
        if abs(float(message.info.resolution) - self._expected_resolution) > 1e-6:
            self._record_error(
                f'Grid resolution={message.info.resolution}, '
                f'expected {self._expected_resolution}.')
        if len(message.data) != self._expected_width * self._expected_height:
            self._record_error(
                f'Grid data length={len(message.data)}, expected '
                f'{self._expected_width * self._expected_height}.')
        if any(value == 100 for value in message.data):
            self._occupied_grid_count += 1
        self._try_finish()

    def _marker_callback(self, message):
        self._marker_count += 1
        additions = [
            marker for marker in message.markers
            if marker.action == Marker.ADD
        ]
        if additions:
            self._nonempty_marker_count += 1
        for marker in additions:
            frame = marker.header.frame_id or 'continental'
            if frame != self._expected_frame:
                self._record_error(
                    f'Marker frame_id={frame}, expected {self._expected_frame}.')
                break
        self._try_finish()

    def _record_error(self, error):
        if error not in self._errors:
            self._errors.append(error)

    def _try_finish(self):
        minimum_outputs = int(
            self._target_messages * self._minimum_output_ratio)
        if (self._input_count >= self._target_messages and
                self._grid_count >= minimum_outputs and
                self._marker_count >= minimum_outputs):
            self._finish('target_reached')

    def _timeout_callback(self):
        self._finish('timeout')

    def _finish(self, reason):
        if self._finished:
            return
        self._finished = True
        minimum_outputs = int(
            self._target_messages * self._minimum_output_ratio)
        checks = {
            'input_target_reached': self._input_count >= self._target_messages,
            'grid_output_ratio': self._grid_count >= minimum_outputs,
            'marker_output_ratio': self._marker_count >= minimum_outputs,
            'message_contract_errors': not self._errors,
        }
        self.passed = all(checks.values())
        result = {
            'schema_version': 1,
            'generated_at_utc': datetime.now(timezone.utc).isoformat(),
            'verdict': 'PASS' if self.passed else 'FAIL',
            'finish_reason': reason,
            'topics': {
                'input': self._object_topic,
                'occupancy_grid': self._grid_topic,
                'markers': self._marker_topic,
            },
            'expected': {
                'frame_id': self._expected_frame,
                'grid_width': self._expected_width,
                'grid_height': self._expected_height,
                'grid_resolution_m': self._expected_resolution,
                'target_messages': self._target_messages,
                'minimum_output_ratio': self._minimum_output_ratio,
            },
            'observed': {
                'input_messages': self._input_count,
                'grid_messages': self._grid_count,
                'marker_messages': self._marker_count,
                'grids_with_occupied_cells': self._occupied_grid_count,
                'marker_arrays_with_additions': self._nonempty_marker_count,
                'scene_contains_accepted_objects': (
                    self._occupied_grid_count > 0 and
                    self._nonempty_marker_count > 0
                ),
            },
            'checks': checks,
            'errors': self._errors,
        }
        self._output_path.parent.mkdir(parents=True, exist_ok=True)
        self._output_path.write_text(
            json.dumps(result, indent=2, ensure_ascii=True) + '\n',
            encoding='utf-8')
        log = self.get_logger().info if self.passed else self.get_logger().error
        log(
            f'Nebula object regression {result["verdict"]}; '
            f'wrote {self._output_path}.')
        self._timeout_timer.cancel()
        raise SystemExit(0 if self.passed else 1)


def main(args=None):
    rclpy.init(args=args)
    node = NebulaObjectRegressionNode()
    exit_code = 1
    try:
        rclpy.spin(node)
    except SystemExit as error:
        exit_code = int(error.code or 0)
    except KeyboardInterrupt:
        if not node._finished:
            try:
                node._finish('interrupted')
            except SystemExit as error:
                exit_code = int(error.code or 0)
        else:
            exit_code = 0 if node.passed else 1
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    sys.exit(exit_code)


if __name__ == '__main__':
    main()
