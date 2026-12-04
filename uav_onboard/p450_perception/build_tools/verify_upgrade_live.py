"""Run the documented aircraft hot-switch and capture subscriber-side metrics."""

import argparse
from collections import defaultdict
import json
from pathlib import Path
import statistics
import subprocess
import threading
import time

import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import MarkerArray


ROOT = Path(__file__).resolve().parent.parent
LOG = ROOT / 'logs'
stages = [
    ('preview', 10, {}),
    ('centerpoint_yolo11s', 65, {'enabled': True}),
    ('pointpillars_yolo11s', 12, {'lidar_backend': 'pointpillars'}),
    ('centerpoint_again', 12, {'lidar_backend': 'centerpoint'}),
    ('one_sweep_no_crop', 9, {'sweeps': 1, 'ceiling_z': None}),
    ('five_sweeps_crop', 10, {'sweeps': 5, 'ceiling_z': 1.85}),
    ('geometry_yolo11n', 9, {'lidar_backend': 'geometric_only', 'rgb_backend': 'yolo11n',
                             'sweeps': 3, 'ceiling_z': 2.15}),
    ('extrinsics_adjust', 3, {}),
    ('extrinsics_save', 3, {}),
    ('stop', 5, {'enabled': False, 'lidar_backend': 'centerpoint', 'rgb_backend': 'yolo11s'}),
]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--prefix', default='upgrade-live')
    parser.add_argument('--quick', action='store_true')
    args = parser.parse_args()
    rclpy.init(args=[])
    node = rclpy.create_node('p450_upgrade_verification')
    counts = defaultdict(int)
    local_delays = defaultdict(list)
    cloud_shape = defaultdict(list)
    frames = set()
    edges = set()
    lock = threading.Lock()
    active = 'preview'

    def callback(name, message):
        with lock:
            counts[(active, name)] += 1
            if name == 'lidar' and message.point_step == 16 and message.width:
                points = np.frombuffer(message.data, dtype='<f4').reshape(-1, 4)
                radius = np.hypot(points[:, 0], points[:, 1])
                z = points[(radius >= .5) & (radius <= 6), 2]
                floor = None
                if len(z):
                    hist, edges_z = np.histogram(z, bins=np.arange(-.40, .26, .025))
                    if hist.max():
                        index = hist.argmax()
                        floor = float((edges_z[index] + edges_z[index + 1]) / 2)
                cloud_shape[active].append((message.width, float(points[:, 2].max()), floor))
            headers = ([message.header] if hasattr(message, 'header') else
                       [item.header for item in getattr(message, 'markers', [])])
            for header in headers[:1]:
                frames.add(header.frame_id)
                stamp = header.stamp.sec + header.stamp.nanosec / 1e9
                local_delays[name].append((time.time() - stamp) * 1000)

    def tf_callback(message):
        with lock:
            counts[(active, 'tf')] += 1
            for transform in message.transforms:
                edges.add((transform.header.frame_id, transform.child_frame_id))

    for message, topic, name in (
            (PointCloud2, '/p450_sensors/lidar', 'lidar'),
            (Image, '/p450_sensors/realsense/image_raw', 'rgb'),
            (CameraInfo, '/p450_sensors/realsense/camera_info', 'camera_info'),
            (MarkerArray, '/p450_sensors/lidar_people', 'people'),
            (MarkerArray, '/p450_sensors/uav_ego', 'ego')):
        node.create_subscription(message, topic, lambda msg, key=name: callback(key, msg), qos_profile_sensor_data)
    node.create_subscription(TFMessage, '/tf', tf_callback, 10)
    spinner = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spinner.start()
    with (LOG / f'{args.prefix}.stderr').open('w') as stderr, (LOG / f'{args.prefix}.jsonl').open('w') as output:
        child = subprocess.Popen(['/usr/bin/python3', str(ROOT / 'viewer.py'), '192.168.1.11', '22',
                                  'amov', str(ROOT / 'ssh/id_ed25519')], cwd=ROOT, stdin=subprocess.PIPE,
                                 stdout=subprocess.PIPE, stderr=stderr, text=True, bufsize=1)
        connected = threading.Event()
        initial = {}
        errors = []
        matched = set()

        def reader():
            for line in child.stdout:
                try:
                    item = json.loads(line)
                except ValueError:
                    continue
                if item.get('model') == 'session' and item.get('state') == 'connected':
                    initial.update(item['settings'])
                    connected.set()
                with lock:
                    item['stage'] = active
                    if item.get('state') == 'error':
                        errors.append(item)
                    if 'fps' in item:
                        matched.add((active, item['model'], item['state'], item.get('backend')))
                print(json.dumps(item), file=output, flush=True)

        collector = threading.Thread(target=reader, daemon=True)
        collector.start()

        def send(fields):
            child.stdin.write(json.dumps(fields) + '\n')
            child.stdin.flush()

        timings = {}
        try:
            if not connected.wait(12):
                raise RuntimeError('Aircraft connection was not established')
            for stage, duration, fields in stages:
                if args.quick:
                    duration = min(duration, 5) if stage != 'preview' else 9
                if stage in ('extrinsics_adjust', 'extrinsics_save'):
                    calibration = initial['extrinsics']
                    if stage == 'extrinsics_adjust':
                        calibration = json.loads(json.dumps(calibration))
                        calibration['translation_m'][0] += -0.01 if calibration['translation_m'][0] > 0 else 0.01
                    fields = dict(cmd='save_extrinsics' if stage.endswith('save') else 'set_config',
                                  extrinsics=calibration)
                print(f'{stage} {duration}s', flush=True)
                with lock:
                    active = stage
                start = time.monotonic()
                if fields:
                    send({**{'cmd': 'set_config'}, **fields})
                while time.monotonic() - start < duration:
                    if child.poll() is not None:
                        raise RuntimeError(f'Viewer exited early with code {child.returncode}')
                    time.sleep(.15)
                timings[stage] = time.monotonic() - start
            send({'cmd': 'disconnect'})
            code = child.wait(timeout=12)
            collector.join(timeout=2)
            if code:
                raise RuntimeError(f'Viewer exited with code {code}')
        finally:
            if child.poll() is None:
                child.stdin.close()
                child.wait(timeout=10)
            rclpy.try_shutdown()
            spinner.join(timeout=2)
            node.destroy_node()

    with lock:
        subscribed = {stage: {'duration_s': round(duration, 2),
                               'dds_frames': {name: count for (which, name), count in counts.items() if which == stage}}
                      for stage, duration in timings.items()}
        local = {name: round(statistics.median(values), 2) for name, values in local_delays.items()}
    for stage, samples in cloud_shape.items():
        if stage in subscribed:
            visible, maximum, floor = zip(*samples)
            valid_floor = [value for value in floor if value is not None]
            subscribed[stage].update(median_visible_points=statistics.median(visible),
                                     median_ceiling_z_observed_m=round(statistics.median(maximum), 4),
                                     median_floor_z_observed_m=round(statistics.median(valid_floor), 4)
                                     if valid_floor else None)
    (LOG / f'{args.prefix}-dds.json').write_text(json.dumps(
        {'stages': subscribed, 'frames': sorted(frames), 'tf_edges': sorted(edges), 'errors': errors,
         'median_receive_minus_ros_stamp_ms': local}, indent=2) + '\n')
    if errors:
        raise RuntimeError(f'Aircraft reported {len(errors)} errors')
    if not args.quick:
        required = {('centerpoint_yolo11s', 'lidar', 'running', 'centerpoint'),
                    ('centerpoint_yolo11s', 'rgb', 'running', 'yolo11s'),
                    ('pointpillars_yolo11s', 'lidar', 'running', 'pointpillars'),
                    ('centerpoint_again', 'lidar', 'running', 'centerpoint'),
                    ('geometry_yolo11n', 'rgb', 'running', 'yolo11n'),
                    ('stop', 'lidar', 'preview', 'centerpoint')}
        if required - matched:
            raise RuntimeError(f'Missing expected backend states: {required - matched}')


if __name__ == '__main__':
    main()
