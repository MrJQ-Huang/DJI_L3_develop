#!/usr/bin/env python3
"""Stream Radar-BEV GridMap messages to compressed, chunked NPZ tensors."""

from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import shutil
import time

from grid_map_msgs.msg import GridMap
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter

from nebula_bev_tools.channel_schema import (
    CHANNEL_ORDER,
    CHANNEL_SCHEMA,
    PERSISTENCE_SCHEMA,
)
from nebula_bev_tools.grid_map_utils import decode_grid_map, grid_map_geometry


class BevExporterNode(Node):
    """Write bounded in-memory chunks and finalize a reproducible dataset manifest."""

    def __init__(self):
        super().__init__('nebula_bev_exporter')
        self.declare_parameter('input_topic', '/radar/nebula/multi_channel_bev')
        self.declare_parameter(
            'output_dir', '~/Desktop/radar_bags/nebula_bev_export')
        self.declare_parameter('scene_id', 'unspecified')
        self.declare_parameter('split', 'unassigned')
        self.declare_parameter('source_bag_path', '')
        self.declare_parameter(
            'producer_config_files',
            Parameter.Type.STRING_ARRAY,
        )
        self.declare_parameter('channel_names', list(CHANNEL_ORDER))
        self.declare_parameter('chunk_size', 100)
        self.declare_parameter('sequence_length', 5)
        self.declare_parameter('sequence_stride', 1)
        self.declare_parameter('idle_timeout_sec', 3.0)
        self.declare_parameter('overwrite', False)

        def value(name):
            return self.get_parameter(name).value

        self._input_topic = str(value('input_topic'))
        self._output_dir = Path(str(value('output_dir'))).expanduser().resolve()
        self._scene_id = str(value('scene_id'))
        self._split = str(value('split')).lower()
        self._source_bag_path = str(value('source_bag_path'))
        self._producer_config_files = tuple(
            str(path) for path in value('producer_config_files'))
        self._channel_names = tuple(str(name) for name in value('channel_names'))
        self._chunk_size = int(value('chunk_size'))
        self._sequence_length = int(value('sequence_length'))
        self._sequence_stride = int(value('sequence_stride'))
        self._idle_timeout = float(value('idle_timeout_sec'))
        self._overwrite = bool(value('overwrite'))
        if self._chunk_size <= 0:
            raise ValueError('chunk_size must be greater than zero.')
        if self._sequence_length <= 0 or self._sequence_stride <= 0:
            raise ValueError(
                'sequence_length and sequence_stride must be greater than zero.')
        if self._split not in ('unassigned', 'train', 'val', 'test'):
            raise ValueError(
                'split must be unassigned, train, val, or test.')
        if not self._scene_id or self._scene_id == 'unspecified':
            self.get_logger().warning(
                'scene_id is unspecified; exported data must not enter a '
                'train/val/test split until a unique continuous-scene ID is set.')
        if not self._channel_names:
            raise ValueError('channel_names cannot be empty.')
        if len(set(self._channel_names)) != len(self._channel_names):
            raise ValueError('channel_names cannot contain duplicates.')
        if self._idle_timeout <= 0.0:
            raise ValueError('idle_timeout_sec must be greater than zero.')
        self._prepare_output_directory()

        self._frames = []
        self._timestamps_ns = []
        self._chunk_records = []
        self._frame_records = []
        self._frame_count = 0
        self._first_timestamp_ns = None
        self._last_timestamp_ns = None
        self._last_receive_wall = None
        self._geometry = None
        self._finalized = False
        self.done = False
        self._subscription = self.create_subscription(
            GridMap, self._input_topic, self._callback, 10)
        self._timer = self.create_timer(0.5, self._check_idle)
        self.get_logger().info(
            f'Exporting {self._input_topic} to {self._output_dir} in chunks of '
            f'{self._chunk_size} frames and {len(self._channel_names)} channels.')

    def _prepare_output_directory(self):
        if self._output_dir.exists():
            if not self._overwrite:
                raise FileExistsError(
                    f'Output directory already exists: {self._output_dir}; '
                    'use overwrite:=true or choose another path.')
            shutil.rmtree(self._output_dir)
        (self._output_dir / 'chunks').mkdir(parents=True)

    def _callback(self, message):
        try:
            layers = decode_grid_map(message, self._channel_names)
        except ValueError as error:
            self.get_logger().error(str(error), throttle_duration_sec=5.0)
            return
        frame = np.stack([layers[name] for name in self._channel_names]).astype(
            np.float32, copy=False)
        geometry = grid_map_geometry(message, frame.shape[1:])
        if self._geometry is None:
            self._geometry = geometry
        elif geometry != self._geometry:
            self.get_logger().error(
                'GridMap geometry changed during export; frame skipped.',
                throttle_duration_sec=5.0)
            return

        timestamp_ns = (
            int(message.header.stamp.sec) * 1_000_000_000 +
            int(message.header.stamp.nanosec))
        self._frames.append(frame)
        self._timestamps_ns.append(timestamp_ns)
        self._frame_count += 1
        self._first_timestamp_ns = (
            timestamp_ns if self._first_timestamp_ns is None
            else self._first_timestamp_ns)
        self._last_timestamp_ns = timestamp_ns
        self._last_receive_wall = time.monotonic()
        if len(self._frames) >= self._chunk_size:
            self._flush_chunk()

    def _flush_chunk(self):
        if not self._frames:
            return
        chunk_index = len(self._chunk_records)
        filename = f'chunk_{chunk_index:05d}.npz'
        path = self._output_dir / 'chunks' / filename
        data = np.stack(self._frames).astype(np.float32, copy=False)
        timestamps = np.asarray(self._timestamps_ns, dtype=np.int64)
        start_frame = self._frame_count - len(self._frames)
        frame_indices = np.arange(
            start_frame, self._frame_count, dtype=np.int64)
        np.savez_compressed(
            path,
            data=data,
            timestamps_ns=timestamps,
            frame_indices=frame_indices,
            channel_names=np.asarray(self._channel_names),
        )
        self._chunk_records.append({
            'file': f'chunks/{filename}',
            'start_frame': int(frame_indices[0]),
            'end_frame_inclusive': int(frame_indices[-1]),
            'frames': int(data.shape[0]),
            'shape': list(data.shape),
            'first_timestamp_ns': int(timestamps[0]),
            'last_timestamp_ns': int(timestamps[-1]),
            'bytes': path.stat().st_size,
        })
        for offset, (frame_index, timestamp_ns) in enumerate(zip(
            frame_indices.tolist(),
            timestamps.tolist(),
        )):
            self._frame_records.append({
                'scene_id': self._scene_id,
                'split': self._split,
                'frame_index': int(frame_index),
                'timestamp_ns': int(timestamp_ns),
                'chunk_file': f'chunks/{filename}',
                'chunk_offset': offset,
            })
        self._frames.clear()
        self._timestamps_ns.clear()
        self.get_logger().info(
            f'Wrote {filename}: {data.shape[0]} frames, {path.stat().st_size} bytes.')

    def _check_idle(self):
        if self._frame_count == 0 or self._last_receive_wall is None:
            return
        if time.monotonic() - self._last_receive_wall < self._idle_timeout:
            return
        self.finalize()
        self.done = True

    def finalize(self):
        if self._finalized or self._frame_count == 0:
            return
        self._flush_chunk()
        duration = (
            (self._last_timestamp_ns - self._first_timestamp_ns) * 1e-9
            if self._first_timestamp_ns is not None and self._last_timestamp_ns is not None
            else None)
        frequency = (
            (self._frame_count - 1) / duration
            if duration is not None and duration > 0.0 and self._frame_count > 1
            else None)
        metadata = {
            'format_version': 2,
            'generated_at_utc': datetime.now(timezone.utc).isoformat(),
            'scene_id': self._scene_id,
            'split': self._split,
            'split_policy': (
                'The entire scene_id has one split. Adjacent frames must '
                'never be randomly distributed across splits.'),
            'source_bag_path': self._source_bag_path,
            'producer_config_snapshots': self._config_snapshots(),
            'source_topic': self._input_topic,
            'dtype': 'float32',
            'tensor_layout': '[frame, channel, x_index, y_index]',
            'channel_order': list(self._channel_names),
            'channel_schema': self._selected_channel_schema(),
            'geometry': self._geometry,
            'frame_count': self._frame_count,
            'first_timestamp_ns': self._first_timestamp_ns,
            'last_timestamp_ns': self._last_timestamp_ns,
            'header_duration_sec': duration,
            'header_frequency_hz': frequency,
            'chunk_size_requested': self._chunk_size,
            'chunk_count': len(self._chunk_records),
            'chunks': self._chunk_records,
            'single_frame_index': 'frames.jsonl',
            'temporal_sequence_index': 'sequences.jsonl',
            'sequence_length': self._sequence_length,
            'sequence_stride': self._sequence_stride,
        }
        self._write_json_atomic(self._output_dir / 'metadata.json', metadata)
        with (self._output_dir / 'index.jsonl').open('w', encoding='utf-8') as output:
            for chunk in self._chunk_records:
                output.write(json.dumps(chunk, ensure_ascii=True) + '\n')
        with (self._output_dir / 'frames.jsonl').open(
            'w', encoding='utf-8'
        ) as output:
            for frame in self._frame_records:
                output.write(json.dumps(frame, ensure_ascii=True) + '\n')
        with (self._output_dir / 'sequences.jsonl').open(
            'w', encoding='utf-8'
        ) as output:
            last_start = self._frame_count - self._sequence_length
            for start in range(
                0,
                max(last_start + 1, 0),
                self._sequence_stride,
            ):
                sequence = {
                    'scene_id': self._scene_id,
                    'split': self._split,
                    'start_frame': start,
                    'end_frame_inclusive': (
                        start + self._sequence_length - 1),
                    'length': self._sequence_length,
                }
                output.write(
                    json.dumps(sequence, ensure_ascii=True) + '\n')
        self._finalized = True

    @staticmethod
    def _write_json_atomic(path, value):
        temporary = path.with_suffix(path.suffix + '.tmp')
        with temporary.open('w', encoding='utf-8') as output:
            json.dump(value, output, ensure_ascii=True, indent=2, allow_nan=False)
        temporary.replace(path)

    def _selected_channel_schema(self):
        schema = dict(CHANNEL_SCHEMA)
        schema['persistence'] = PERSISTENCE_SCHEMA
        return {
            name: schema.get(name, {
                'unit': 'unknown',
                'defined_range': None,
                'meaning': 'Custom GridMap layer.',
                'zero_meaning': 'Layer-specific.',
                'nan_meaning': 'Layer-specific.',
            })
            for name in self._channel_names
        }

    def _config_snapshots(self):
        snapshots = []
        for configured_path in self._producer_config_files:
            path = Path(configured_path).expanduser().resolve()
            if not path.is_file():
                snapshots.append({
                    'path': str(path),
                    'exists': False,
                    'sha256': None,
                    'content': None,
                })
                continue
            content = path.read_text(encoding='utf-8')
            snapshots.append({
                'path': str(path),
                'exists': True,
                'sha256': hashlib.sha256(content.encode('utf-8')).hexdigest(),
                'content': content,
            })
        return snapshots


def main(args=None):
    rclpy.init(args=args)
    node = BevExporterNode()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.5)
    except KeyboardInterrupt:
        pass
    except RuntimeError:
        if rclpy.ok():
            raise
    finally:
        node.finalize()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
