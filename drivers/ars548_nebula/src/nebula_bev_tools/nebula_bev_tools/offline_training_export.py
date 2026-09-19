#!/usr/bin/env python3
"""Export recorded Nebula ARS548 messages to a versioned training dataset."""

import argparse
from bisect import bisect_left
import csv
from datetime import datetime, timezone
import json
from math import atan2, isfinite
from pathlib import Path
import shutil

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

from nebula_bev_tools.adapters import (
    nebula_detection_list,
    nebula_object_list,
)


POINT_FIELDS = (
    'x_m',
    'y_m',
    'z_m',
    'radial_velocity_mps',
    'rcs_dbsm',
    'confidence',
    'time_offset_s',
)
TRAINING_CLASSES = ('car', 'truck', 'motorcycle', 'bicycle', 'pedestrian')
VEHICLE_CLASSES = frozenset(('car', 'truck', 'motorcycle', 'bicycle'))
DEFAULT_HEIGHTS = {
    'car': 1.6,
    'truck': 3.0,
    'motorcycle': 1.5,
    'bicycle': 1.5,
    'pedestrian': 1.7,
    'animal': 1.0,
    'hazard': 1.0,
    'unknown': 1.2,
}


def _json_dump(path, value):
    temporary = path.with_suffix(path.suffix + '.tmp')
    with temporary.open('w', encoding='utf-8') as output:
        json.dump(value, output, indent=2, ensure_ascii=True, allow_nan=False)
    temporary.replace(path)


def _stamp_ns(header):
    return int(header.stamp.sec) * 1_000_000_000 + int(header.stamp.nanosec)


def _quaternion_rotation(quaternion):
    x, y, z, w = quaternion
    norm = np.linalg.norm((x, y, z, w))
    if norm == 0.0:
        raise ValueError('Static transform has a zero quaternion.')
    x, y, z, w = np.asarray((x, y, z, w), dtype=np.float64) / norm
    return np.asarray([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w),
         2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z),
         2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w),
         1 - 2 * (x * x + y * y)],
    ], dtype=np.float64)


def _transform_matrix(transform):
    translation = transform.translation
    rotation = transform.rotation
    matrix = np.eye(4, dtype=np.float64)
    matrix[:3, :3] = _quaternion_rotation((
        rotation.x, rotation.y, rotation.z, rotation.w))
    matrix[:3, 3] = (translation.x, translation.y, translation.z)
    return matrix


class StaticTransformGraph:
    """Resolve transforms recorded on /tf_static without a running tf2 node."""

    def __init__(self):
        self._edges = {}
        self.records = []

    def add_message(self, message):
        for stamped in message.transforms:
            parent = str(stamped.header.frame_id).lstrip('/')
            child = str(stamped.child_frame_id).lstrip('/')
            child_to_parent = _transform_matrix(stamped.transform)
            self._edges.setdefault(child, []).append(
                (parent, child_to_parent))
            self._edges.setdefault(parent, []).append(
                (child, np.linalg.inv(child_to_parent)))
            self.records.append({
                'parent_frame': parent,
                'child_frame': child,
                'matrix_parent_from_child': child_to_parent.tolist(),
            })

    def resolve(self, source, target):
        source = str(source).lstrip('/')
        target = str(target).lstrip('/')
        if source == target:
            return np.eye(4, dtype=np.float64)
        queue = [(source, np.eye(4, dtype=np.float64))]
        visited = {source}
        while queue:
            current, current_from_source = queue.pop(0)
            for neighbor, neighbor_from_current in self._edges.get(
                current, []
            ):
                if neighbor in visited:
                    continue
                neighbor_from_source = (
                    neighbor_from_current @ current_from_source)
                if neighbor == target:
                    return neighbor_from_source
                visited.add(neighbor)
                queue.append((neighbor, neighbor_from_source))
        raise ValueError(
            f'No /tf_static path from {source!r} to {target!r}.')


def _open_reader(path):
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(path), storage_id='sqlite3'),
        rosbag2_py.ConverterOptions(
            input_serialization_format='cdr',
            output_serialization_format='cdr'),
    )
    topic_types = {
        item.name: item.type for item in reader.get_all_topics_and_types()}
    return reader, topic_types


def _read_static_transforms(bag_path):
    graph = StaticTransformGraph()
    reader, topic_types = _open_reader(bag_path)
    if '/tf_static' not in topic_types:
        return graph
    message_type = get_message(topic_types['/tf_static'])
    while reader.has_next():
        topic, serialized, _ = reader.read_next()
        if topic == '/tf_static':
            graph.add_message(deserialize_message(serialized, message_type))
    return graph


def _transform_position(position, matrix):
    homogeneous = np.asarray((*position, 1.0), dtype=np.float64)
    return tuple((matrix @ homogeneous)[:3].tolist())


def detection_matrix(records, transform):
    """Create the finite seven-float training contract for one radar frame."""
    rows = []
    dropped_invalid = 0
    dropped_confidence = 0
    for record in records:
        if not record.valid_measurement:
            dropped_invalid += 1
            continue
        if record.confidence is None:
            dropped_confidence += 1
            continue
        position = _transform_position(record.position_xyz, transform)
        values = (
            *position,
            record.radial_velocity_mps,
            record.rcs_dbsm,
            record.confidence,
            0.0,
        )
        if not all(isfinite(value) for value in values):
            dropped_invalid += 1
            continue
        rows.append(values)
    points = np.asarray(rows, dtype=np.float32)
    if points.size == 0:
        points = np.empty((0, len(POINT_FIELDS)), dtype=np.float32)
    return points, dropped_invalid, dropped_confidence


def _object_to_pseudo_label(record, transform, minimum_existence,
                            minimum_class_probability):
    probability = record.existence_probability
    if (
        not record.validity.position or
        not record.validity.size or
        probability is None or
        probability < minimum_existence
    ):
        return None
    position = _transform_position(record.position_xyz, transform)
    rotation = transform[:3, :3]
    yaw_offset = atan2(rotation[1, 0], rotation[0, 0])
    class_probabilities = dict(record.classification_probabilities)
    class_name = max(class_probabilities, key=class_probabilities.get)
    class_probability = float(class_probabilities[class_name])
    length, width, _ = record.size_lwh
    height = DEFAULT_HEIGHTS[class_name]
    velocity = rotation @ np.asarray(
        (*record.relative_velocity_xy, 0.0), dtype=np.float64)
    eligible = (
        class_name in TRAINING_CLASSES and
        class_probability >= minimum_class_probability)
    quality_flags = [
        'objectlist_internal_tracker',
        'not_independent_ground_truth',
    ]
    if class_name in ('hazard', 'unknown'):
        quality_flags.append('non_training_class')
    if not eligible:
        quality_flags.append('below_training_class_gate')
    return {
        'object_id': int(record.object_id),
        'class_name': class_name,
        'class_probability': class_probability,
        'class_probabilities': class_probabilities,
        'existence_probability': float(probability),
        'bbox_3d': [
            float(position[0]),
            float(position[1]),
            float(position[2]),
            float(length),
            float(width),
            float(height),
            float(record.orientation_yaw_rad + yaw_offset),
        ],
        'relative_velocity_mps': [float(velocity[0]), float(velocity[1])],
        'age': int(record.age),
        'movement_status': int(record.movement_status),
        'measurement_status': int(record.measurement_status),
        'position_reference': int(record.position_reference),
        'is_pseudo': True,
        'training_eligible': bool(eligible),
        'quality_flags': quality_flags,
    }


def _nearest_timestamp(sorted_timestamps, target):
    if not sorted_timestamps:
        return None
    index = bisect_left(sorted_timestamps, target)
    candidates = []
    if index < len(sorted_timestamps):
        candidates.append(sorted_timestamps[index])
    if index > 0:
        candidates.append(sorted_timestamps[index - 1])
    return min(candidates, key=lambda value: abs(value - target))


def _frame_scene_type(labels):
    eligible = {
        item['class_name'] for item in labels if item['training_eligible']}
    has_vehicle = bool(eligible & VEHICLE_CLASSES)
    has_pedestrian = 'pedestrian' in eligible
    if has_vehicle and has_pedestrian:
        return 'mixed'
    if has_vehicle:
        return 'vehicle'
    if has_pedestrian:
        return 'pedestrian'
    if labels:
        return 'other'
    return 'empty'


def _write_auto_segments(path, frames):
    if not frames:
        return
    segments = []
    start = 0
    current = frames[0]['auto_scene_type']
    for index in range(1, len(frames) + 1):
        changed = (
            index == len(frames) or
            frames[index]['auto_scene_type'] != current)
        if not changed:
            continue
        segments.append((start, index - 1, current))
        if index < len(frames):
            start = index
            current = frames[index]['auto_scene_type']
    with path.open('w', encoding='utf-8', newline='') as output:
        writer = csv.writer(output)
        writer.writerow((
            'scene_id', 'start_frame', 'end_frame_inclusive',
            'start_timestamp_ns', 'end_timestamp_ns', 'scene_type',
            'source', 'review_status', 'notes'))
        for start, end, scene_type in segments:
            writer.writerow((
                frames[start]['scene_id'], start, end,
                frames[start]['timestamp_ns'], frames[end]['timestamp_ns'],
                scene_type, 'objectlist_auto', 'unreviewed', ''))


def export_bag(args):
    bag_path = args.bag_path.expanduser().resolve()
    output_dir = args.output_dir.expanduser().resolve()
    if output_dir.exists():
        if not args.overwrite:
            raise FileExistsError(
                f'Output exists: {output_dir}; pass --overwrite '
                'to replace it.')
        shutil.rmtree(output_dir)
    for directory in ('points', 'metadata', 'pseudo_labels', 'annotations'):
        (output_dir / directory).mkdir(parents=True, exist_ok=True)

    graph = _read_static_transforms(bag_path)
    transform = graph.resolve(args.source_frame, args.target_frame)
    reader, topic_types = _open_reader(bag_path)
    required = (args.detection_topic, args.object_topic)
    missing = [topic for topic in required if topic not in topic_types]
    if missing:
        raise ValueError(f'Missing required bag topics: {missing}')
    detection_type = get_message(topic_types[args.detection_topic])
    object_type = get_message(topic_types[args.object_topic])

    frames = []
    object_frames = {}
    total_raw_points = 0
    total_saved_points = 0
    dropped_invalid = 0
    dropped_confidence = 0
    while reader.has_next():
        topic, serialized, _ = reader.read_next()
        if topic == args.detection_topic:
            message = deserialize_message(serialized, detection_type)
            records = nebula_detection_list(message)
            timestamp_ns = _stamp_ns(message.header)
            points, invalid_count, confidence_count = detection_matrix(
                records, transform)
            frame_index = len(frames)
            stem = f'{frame_index:06d}'
            points.tofile(output_dir / 'points' / f'{stem}.bin')
            total_raw_points += len(records)
            total_saved_points += len(points)
            dropped_invalid += invalid_count
            dropped_confidence += confidence_count
            frame = {
                'scene_id': args.scene_id,
                'frame_index': frame_index,
                'timestamp_ns': timestamp_ns,
                'frame_id': args.target_frame,
                'lidar_points': {
                    'lidar_path': f'points/{stem}.bin',
                    'num_pts_feats': len(POINT_FIELDS),
                    'point_fields': list(POINT_FIELDS),
                },
                'raw_detection_count': len(records),
                'saved_point_count': len(points),
                'dropped_invalid_count': invalid_count,
                'dropped_invalid_confidence_count': confidence_count,
            }
            frames.append(frame)
        elif topic == args.object_topic:
            message = deserialize_message(serialized, object_type)
            timestamp_ns = _stamp_ns(message.header)
            labels = []
            for record in nebula_object_list(message):
                label = _object_to_pseudo_label(
                    record,
                    transform,
                    args.minimum_existence_probability,
                    args.minimum_class_probability,
                )
                if label is not None:
                    labels.append(label)
            object_frames[timestamp_ns] = labels

    object_timestamps = sorted(object_frames)
    for frame in frames:
        nearest = _nearest_timestamp(object_timestamps, frame['timestamp_ns'])
        delta_ns = None if nearest is None else nearest - frame['timestamp_ns']
        labels = []
        if (
            nearest is not None and
            abs(delta_ns) <= args.sync_tolerance_ms * 1e6
        ):
            labels = object_frames[nearest]
        pseudo = {
            'scene_id': args.scene_id,
            'frame_index': frame['frame_index'],
            'timestamp_ns': frame['timestamp_ns'],
            'object_timestamp_ns': nearest,
            'sync_delta_ns': delta_ns,
            'is_independent_ground_truth': False,
            'source': 'ARS548 ObjectList internal tracker',
            'instances': labels,
        }
        stem = f"{frame['frame_index']:06d}"
        _json_dump(output_dir / 'pseudo_labels' / f'{stem}.json', pseudo)
        frame['pseudo_label_path'] = f'pseudo_labels/{stem}.json'
        frame['pseudo_instance_count'] = len(labels)
        frame['training_eligible_pseudo_count'] = sum(
            item['training_eligible'] for item in labels)
        frame['auto_scene_type'] = _frame_scene_type(labels)
        _json_dump(output_dir / 'metadata' / f'{stem}.json', frame)

    with (output_dir / 'frames.jsonl').open('w', encoding='utf-8') as output:
        for frame in frames:
            output.write(json.dumps(frame, ensure_ascii=True) + '\n')
    with (output_dir / 'timestamps.txt').open('w', encoding='utf-8') as output:
        for frame in frames:
            output.write(f"{frame['timestamp_ns']}\n")
    _write_auto_segments(
        output_dir / 'annotations' / 'segments_auto.csv', frames)
    calibration = {
        'status': 'provisional_fixed_platform_initial_calibration',
        'source_frame': args.source_frame,
        'target_frame': args.target_frame,
        'matrix_target_from_source': transform.tolist(),
        'recorded_static_transforms': graph.records,
        'warning': (
            'This is not the final vehicle base_link to radar_front '
            'calibration.'),
    }
    _json_dump(output_dir / 'calibration.json', calibration)
    duration_sec = (
        (frames[-1]['timestamp_ns'] - frames[0]['timestamp_ns']) * 1e-9
        if len(frames) > 1 else 0.0)
    scene = {
        'format_name': 'ARS548_NEBULA_RADAR_POINTS',
        'format_version': 1,
        'generated_at_utc': datetime.now(timezone.utc).isoformat(),
        'scene_id': args.scene_id,
        'split': 'unassigned',
        'source_bag_path': str(bag_path),
        'frame_id': args.target_frame,
        'point_dtype': 'float32',
        'point_layout': '[point, feature]',
        'point_fields': list(POINT_FIELDS),
        'timestamp_policy': (
            'Absolute frame time is int64 nanoseconds in metadata; '
            'point time_offset_s is relative to that frame time.'),
        'frame_count': len(frames),
        'duration_sec': duration_sec,
        'frequency_hz': (
            (len(frames) - 1) / duration_sec if duration_sec > 0.0 else None),
        'total_raw_detection_count': total_raw_points,
        'total_saved_point_count': total_saved_points,
        'dropped_invalid_count': dropped_invalid,
        'dropped_invalid_confidence_count': dropped_confidence,
        'pseudo_label_policy': {
            'source': 'ARS548 ObjectList internal tracker',
            'is_independent_ground_truth': False,
            'minimum_existence_probability': (
                args.minimum_existence_probability),
            'minimum_class_probability': args.minimum_class_probability,
            'allowed_training_classes': list(TRAINING_CLASSES),
        },
    }
    _json_dump(output_dir / 'scene.json', scene)
    return scene


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag_path', type=Path)
    parser.add_argument('output_dir', type=Path)
    parser.add_argument('--scene-id', required=True)
    parser.add_argument('--detection-topic', default='/continental_detections')
    parser.add_argument('--object-topic', default='/continental_objects')
    parser.add_argument('--source-frame', default='continental')
    parser.add_argument('--target-frame', default='ground_base')
    parser.add_argument('--sync-tolerance-ms', type=float, default=30.0)
    parser.add_argument(
        '--minimum-existence-probability', type=float, default=0.6)
    parser.add_argument(
        '--minimum-class-probability', type=float, default=0.5)
    parser.add_argument('--overwrite', action='store_true')
    return parser.parse_args()


def main():
    args = parse_args()
    scene = export_bag(args)
    print(json.dumps(scene, indent=2, ensure_ascii=True))


if __name__ == '__main__':
    main()
