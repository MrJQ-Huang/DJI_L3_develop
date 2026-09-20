#!/usr/bin/env python3
"""Stream the tracked ARS548 corner-reflector marker as JSON lines."""

import argparse
import json
import math
import re
import sys

import rclpy
from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray


DETAIL_PATTERN = re.compile(
    r"r=(?P<range>-?[0-9.]+) m\s+az=(?P<az>-?[0-9.]+) deg.*"
    r"el=(?P<el>-?[0-9.]+) deg\s+RCS=(?P<rcs>-?[0-9.]+) dBsm\s+"
    r"PPV=(?P<ppv>-?[0-9.]+)%",
    re.DOTALL,
)


class MarkerStream(Node):
    def __init__(self, topic):
        super().__init__("air_ground_perception_radar_stream")
        self.create_subscription(MarkerArray, topic, self.callback, 10)

    def callback(self, message):
        sphere = next((item for item in message.markers
                       if item.type == Marker.SPHERE and item.action == Marker.ADD), None)
        if sphere is None:
            self.emit({"detected": False})
            return
        label = next((item.text for item in message.markers
                      if item.type == Marker.TEXT_VIEW_FACING and item.action == Marker.ADD), "")
        x, y, z = sphere.pose.position.x, sphere.pose.position.y, sphere.pose.position.z
        result = {
            "detected": True,
            "frame_id": sphere.header.frame_id,
            "stamp_ns": sphere.header.stamp.sec * 1_000_000_000 + sphere.header.stamp.nanosec,
            "x": x, "y": y, "z": z,
            "range": math.sqrt(x * x + y * y + z * z),
            "azimuth": math.degrees(math.atan2(y, x)),
            "elevation": math.degrees(math.atan2(z, math.hypot(x, y))),
        }
        match = DETAIL_PATTERN.search(label)
        if match:
            result.update({name: float(value) for name, value in match.groupdict().items()})
        self.emit(result)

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
