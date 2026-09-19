#!/usr/bin/env python3
"""Validate normalized Nebula DetectionList to multi-channel BEV replay."""

from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import sys

from continental_msgs.msg import ContinentalArs548DetectionList
from grid_map_msgs.msg import GridMap
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from nebula_bev_tools.channel_schema import CHANNEL_ORDER
from nebula_bev_tools.grid_map_utils import decode_grid_map


class NebulaBevRegressionNode(Node):
    """Check packet-decoded Nebula frames and normalized BEV outputs."""

    def __init__(self):
        super().__init__('nebula_bev_regression')
        self._declare_parameters()
        self._read_parameters()
        self._input_count = 0
        self._grid_count = 0
        self._nonempty_grid_count = 0
        self._errors = []
        self._grid_digest = hashlib.sha256()
        self._digest_frame_count = 0
        self._finished = False
        self.passed = False

        self.create_subscription(
            ContinentalArs548DetectionList,
            self._detection_topic,
            self._detection_callback,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            GridMap,
            self._grid_topic,
            self._grid_callback,
            10,
        )
        self._timeout_timer = self.create_timer(
            self._timeout_sec, self._timeout_callback)
        self.get_logger().info(
            f'Validating {self._target_messages} Nebula detection frames.')

    def _declare_parameters(self):
        parameters = {
            'detection_topic': '/continental_detections',
            'grid_topic': '/radar/nebula/multi_channel_bev',
            'output_path': '/tmp/nebula_bev_regression.json',
            'target_messages': 100,
            'minimum_output_ratio': 0.9,
            'expected_frame_id': 'continental',
            'expected_size_x': 160,
            'expected_size_y': 120,
            'expected_resolution': 0.5,
            'timeout_sec': 25.0,
        }
        for name, default in parameters.items():
            self.declare_parameter(name, default)

    def _read_parameters(self):
        def value(name):
            return self.get_parameter(name).value

        self._detection_topic = str(value('detection_topic'))
        self._grid_topic = str(value('grid_topic'))
        self._output_path = Path(str(value('output_path'))).expanduser()
        self._target_messages = int(value('target_messages'))
        self._minimum_output_ratio = float(value('minimum_output_ratio'))
        self._expected_frame = str(value('expected_frame_id'))
        self._expected_size_x = int(value('expected_size_x'))
        self._expected_size_y = int(value('expected_size_y'))
        self._expected_resolution = float(value('expected_resolution'))
        self._timeout_sec = float(value('timeout_sec'))

    def _detection_callback(self, message):
        self._input_count += 1
        if message.header.frame_id != self._expected_frame:
            self._record_error(
                f'Detection frame={message.header.frame_id}, '
                f'expected {self._expected_frame}.')
        self._try_finish()

    def _grid_callback(self, message):
        self._grid_count += 1
        if message.header.frame_id != self._expected_frame:
            self._record_error(
                f'Grid frame={message.header.frame_id}, '
                f'expected {self._expected_frame}.')
        if abs(
            float(message.info.resolution) -
            self._expected_resolution
        ) > 1e-6:
            self._record_error(
                f'Resolution={message.info.resolution}, '
                f'expected {self._expected_resolution}.')
        try:
            layers = decode_grid_map(message, CHANNEL_ORDER)
        except ValueError as error:
            self._record_error(str(error))
            self._try_finish()
            return
        expected_shape = (
            self._expected_size_x, self._expected_size_y)
        if any(values.shape != expected_shape for values in layers.values()):
            self._record_error(
                f'Layer shape differs from {expected_shape}.')
        occupancy = layers['occupancy']
        digest_target = int(
            self._target_messages * self._minimum_output_ratio)
        if self._digest_frame_count < digest_target:
            for name in CHANNEL_ORDER:
                self._grid_digest.update(
                    np.ascontiguousarray(layers[name]).tobytes())
            self._digest_frame_count += 1
        if np.any(np.isfinite(occupancy) & (occupancy > 0.0)):
            self._nonempty_grid_count += 1
        self._try_finish()

    def _record_error(self, error):
        if error not in self._errors:
            self._errors.append(error)

    def _try_finish(self):
        minimum_outputs = int(
            self._target_messages * self._minimum_output_ratio)
        if (
            self._input_count >= self._target_messages and
            self._grid_count >= minimum_outputs
        ):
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
            'input_target_reached': (
                self._input_count >= self._target_messages),
            'grid_output_ratio': self._grid_count >= minimum_outputs,
            'nonempty_grid_observed': self._nonempty_grid_count > 0,
            'message_contract_errors': not self._errors,
        }
        self.passed = all(checks.values())
        result = {
            'schema_version': 1,
            'generated_at_utc': datetime.now(timezone.utc).isoformat(),
            'verdict': 'PASS' if self.passed else 'FAIL',
            'finish_reason': reason,
            'topics': {
                'input': self._detection_topic,
                'grid': self._grid_topic,
            },
            'expected': {
                'frame_id': self._expected_frame,
                'shape_x_y': [
                    self._expected_size_x,
                    self._expected_size_y,
                ],
                'resolution_m': self._expected_resolution,
                'layers': list(CHANNEL_ORDER),
                'target_messages': self._target_messages,
                'minimum_output_ratio': self._minimum_output_ratio,
            },
            'observed': {
                'input_messages': self._input_count,
                'grid_messages': self._grid_count,
                'nonempty_grids': self._nonempty_grid_count,
                'ordered_layer_sha256': self._grid_digest.hexdigest(),
                'digest_frames': self._digest_frame_count,
            },
            'checks': checks,
            'errors': self._errors,
        }
        self._output_path.parent.mkdir(parents=True, exist_ok=True)
        self._output_path.write_text(
            json.dumps(result, indent=2, ensure_ascii=True) + '\n',
            encoding='utf-8',
        )
        log = self.get_logger().info if self.passed else self.get_logger().error
        log(
            f'Nebula BEV regression {result["verdict"]}; '
            f'wrote {self._output_path}.')
        self._timeout_timer.cancel()
        raise SystemExit(0 if self.passed else 1)


def main(args=None):
    rclpy.init(args=args)
    node = NebulaBevRegressionNode()
    exit_code = 1
    try:
        rclpy.spin(node)
    except SystemExit as error:
        exit_code = int(error.code or 0)
    except KeyboardInterrupt:
        exit_code = 0 if node.passed else 1
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    sys.exit(exit_code)


if __name__ == '__main__':
    main()
