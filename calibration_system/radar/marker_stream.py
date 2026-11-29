#!/usr/bin/env python3
"""Stream the tracked ARS548 corner-reflector marker as JSON lines."""

import argparse
import json
import sys

import rclpy
from rclpy.node import Node
from visualization_msgs.msg import MarkerArray
from .marker_payload import marker_message_to_payload


class MarkerStream(Node):
    def __init__(self, topic):
        super().__init__("air_ground_perception_radar_stream")
        self.create_subscription(MarkerArray, topic, self.callback, 10)

    def callback(self, message):
        self.emit(marker_message_to_payload(message))

    @staticmethod
    def emit(value):
        try:
            print(json.dumps(value, separators=(",", ":")), flush=True)
        except BrokenPipeError:
            # The GUI intentionally closes this pipe when its radar page stops.
            # Detach stdout before shutdown so interpreter finalization cannot
            # report another BrokenPipeError.
            sys.stdout = open("/dev/null", "w", encoding="utf-8")
            if rclpy.ok():
                rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--topic", default="/radar/calibration/corner_reflector")
    args = parser.parse_args()
    rclpy.init()
    node = MarkerStream(args.topic)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    except RuntimeError:
        # rclpy's own signal handler may invalidate the context while spin is
        # waiting.  Treat that normal shutdown race as clean termination.
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
