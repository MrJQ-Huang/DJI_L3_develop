#!/usr/bin/env python3
"""Audit Nebula ARS548 rosbag2 timing, completeness, and field values."""

import argparse
from collections import defaultdict
from datetime import datetime, timezone
import json
from math import isfinite, sqrt
from pathlib import Path

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


REQUIRED_RADAR_TOPICS = (
    '/nebula_packets',
    '/continental_detections',
    '/continental_objects',
    '/detection_points',
    '/object_points',
    '/scan_raw',
    '/objects_raw',
    '/radar_objects',
    '/radar_info',
    '/diagnostics',
)

FUTURE_PLATFORM_TOPICS = (
    '/tf',
    '/tf_static',
    '/odometry',
    '/imu/data',
    '/vehicle/status/velocity_status',
    '/vehicle/status/steering_status',
    '/camera/image_raw',
    '/camera/camera_info',
)


class NumericStats:
    """Streaming finite-value statistics."""

    def __init__(self):
        self.count = 0
        self.non_finite = 0
        self.minimum = None
        self.maximum = None
        self.mean = 0.0
        self.m2 = 0.0

    def add(self, value):
        value = float(value)
        if not isfinite(value):
            self.non_finite += 1
            return
        self.count += 1
        self.minimum = value if self.minimum is None else min(
            self.minimum, value)
        self.maximum = value if self.maximum is None else max(
            self.maximum, value)
        delta = value - self.mean
        self.mean += delta / self.count
        self.m2 += delta * (value - self.mean)

    def result(self):
        variance = self.m2 / (self.count - 1) if self.count > 1 else 0.0
        return {
            'count': self.count,
            'non_finite': self.non_finite,
            'min': self.minimum,
            'max': self.maximum,
            'mean': self.mean if self.count else None,
            'stddev': sqrt(variance) if self.count else None,
        }


class TopicTiming:
    """Header timestamp timing and continuity statistics."""

    def __init__(self):
        self.count = 0
        self.first_ns = None
        self.last_ns = None
        self.negative_or_zero_steps = 0
        self.maximum_gap_ns = 0
        self.estimated_dropped_frames = 0

    def add(self, message):
        stamp = message.header.stamp
        timestamp_ns = int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)
        if self.last_ns is not None:
            delta = timestamp_ns - self.last_ns
            if delta <= 0:
                self.negative_or_zero_steps += 1
            else:
                self.maximum_gap_ns = max(self.maximum_gap_ns, delta)
                expected_period_ns = 50_000_000
                if delta > expected_period_ns * 1.5:
                    self.estimated_dropped_frames += max(
                        round(delta / expected_period_ns) - 1,
                        0,
                    )
        self.first_ns = (
            timestamp_ns if self.first_ns is None else self.first_ns)
        self.last_ns = timestamp_ns
        self.count += 1

    def result(self):
        duration = (
            (self.last_ns - self.first_ns) * 1e-9
            if self.count > 1 else 0.0
        )
        frequency = (
            (self.count - 1) / duration
            if duration > 0.0 else None
        )
        return {
            'messages': self.count,
            'duration_sec': duration,
            'frequency_hz': frequency,
            'negative_or_zero_timestamp_steps': (
                self.negative_or_zero_steps),
            'maximum_gap_sec': self.maximum_gap_ns * 1e-9,
            'estimated_dropped_frames_at_20hz': (
                self.estimated_dropped_frames),
        }


class NebulaBagAudit:
    """Collect thesis-relevant ARS548 data quality statistics."""

    def __init__(self):
        self.timing = {
            '/continental_detections': TopicTiming(),
            '/continental_objects': TopicTiming(),
        }
        self.detection_counts = NumericStats()
        self.object_counts = NumericStats()
        self.detection_fields = {
            name: NumericStats() for name in (
                'range_m',
                'azimuth_rad',
                'elevation_rad',
                'range_rate_mps',
                'rcs_dbsm',
                'ppv_percent',
            )
        }
        self.object_fields = {
            name: NumericStats() for name in (
                'position_x_m',
                'position_y_m',
                'relative_velocity_x_mps',
                'relative_velocity_y_mps',
                'existence_percent',
                'length_m',
                'width_m',
                'age_frames',
            )
        }
        self.invalid_detection_count = 0
        self.object_tracks = defaultdict(
            lambda: {
                'first_ns': None,
                'last_ns': None,
                'frames': 0,
            })

    def add_detection_list(self, message):
        self.timing['/continental_detections'].add(message)
        self.detection_counts.add(len(message.detections))
        for detection in message.detections:
            invalid = any((
                detection.invalid_distance,
                detection.invalid_azimuth,
                detection.invalid_elevation,
                detection.invalid_range_rate,
            ))
            if invalid:
                self.invalid_detection_count += 1
            values = {
                'range_m': detection.range,
                'azimuth_rad': detection.azimuth_angle,
                'elevation_rad': detection.elevation_angle,
                'range_rate_mps': detection.range_rate,
                'rcs_dbsm': detection.rcs,
                'ppv_percent': detection.raw_positive_predictive_value,
            }
            for name, value in values.items():
                self.detection_fields[name].add(value)

    def add_object_list(self, message):
        self.timing['/continental_objects'].add(message)
        self.object_counts.add(len(message.objects))
        stamp = message.header.stamp
        timestamp_ns = int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)
        for radar_object in message.objects:
            values = {
                'position_x_m': radar_object.position.x,
                'position_y_m': radar_object.position.y,
                'relative_velocity_x_mps': radar_object.relative_velocity.x,
                'relative_velocity_y_mps': radar_object.relative_velocity.y,
                'existence_percent': (
                    radar_object.raw_existence_probability),
                'length_m': radar_object.shape_length_edge_mean,
                'width_m': radar_object.shape_width_edge_mean,
                'age_frames': radar_object.age,
            }
            for name, value in values.items():
                self.object_fields[name].add(value)
            track = self.object_tracks[int(radar_object.object_id)]
            track['first_ns'] = (
                timestamp_ns
                if track['first_ns'] is None else track['first_ns'])
            track['last_ns'] = timestamp_ns
            track['frames'] += 1

    def result(self):
        tracks = []
        for object_id, track in sorted(self.object_tracks.items()):
            duration = (
                (track['last_ns'] - track['first_ns']) * 1e-9
                if track['frames'] > 1 else 0.0
            )
            tracks.append({
                'object_id': object_id,
                'frames': track['frames'],
                'duration_sec': duration,
            })
        return {
            'timing': {
                topic: timing.result()
                for topic, timing in self.timing.items()
            },
            'detections': {
                'per_frame': self.detection_counts.result(),
                'invalid_required_geometry_or_doppler': (
                    self.invalid_detection_count),
                'fields': {
                    name: stats.result()
                    for name, stats in self.detection_fields.items()
                },
            },
            'objects': {
                'per_frame': self.object_counts.result(),
                'fields': {
                    name: stats.result()
                    for name, stats in self.object_fields.items()
                },
                'unique_object_ids': len(tracks),
                'track_lifetimes': tracks,
            },
        }


def parse_arguments():
    parser = argparse.ArgumentParser(
        description='Audit a decoded Nebula ARS548 rosbag2 directory.')
    parser.add_argument('bag_path')
    parser.add_argument('-o', '--output', required=True)
    parser.add_argument('--storage-id', default='sqlite3')
    return parser.parse_args()


def main():
    args = parse_arguments()
    bag_path = Path(args.bag_path).expanduser().resolve()
    output_path = Path(args.output).expanduser().resolve()
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(
            uri=str(bag_path),
            storage_id=args.storage_id,
        ),
        rosbag2_py.ConverterOptions('', ''),
    )
    topic_types = {
        item.name: item.type for item in reader.get_all_topics_and_types()
    }
    decoded_topics = (
        '/continental_detections',
        '/continental_objects',
    )
    missing_decoded = [
        topic for topic in decoded_topics if topic not in topic_types
    ]
    if missing_decoded:
        raise SystemExit(
            f'Missing decoded topics: {", ".join(missing_decoded)}')
    message_types = {
        topic: get_message(topic_types[topic]) for topic in decoded_topics
    }
    audit = NebulaBagAudit()
    while reader.has_next():
        topic, serialized, _ = reader.read_next()
        if topic not in message_types:
            continue
        message = deserialize_message(serialized, message_types[topic])
        if topic == '/continental_detections':
            audit.add_detection_list(message)
        else:
            audit.add_object_list(message)

    topic_names = set(topic_types)
    result = {
        'schema_version': 1,
        'generated_at_utc': datetime.now(timezone.utc).isoformat(),
        'bag_path': str(bag_path),
        'topic_completeness': {
            'required_radar': {
                topic: topic in topic_names
                for topic in REQUIRED_RADAR_TOPICS
            },
            'future_vehicle_camera': {
                topic: topic in topic_names
                for topic in FUTURE_PLATFORM_TOPICS
            },
            'complete_radar_recording': all(
                topic in topic_names for topic in REQUIRED_RADAR_TOPICS),
            'complete_vehicle_multimodal_recording': all(
                topic in topic_names for topic in FUTURE_PLATFORM_TOPICS),
        },
        'statistics': audit.result(),
    }
    output_path.parent.mkdir(parents=True, exist_ok=True)
    output_path.write_text(
        json.dumps(result, indent=2, ensure_ascii=True) + '\n',
        encoding='utf-8',
    )
    print(f'Wrote Nebula bag audit: {output_path}')


if __name__ == '__main__':
    main()
