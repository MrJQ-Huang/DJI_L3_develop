"""RViz panel companion: SSH transport, ROS 2 publishers, and status events."""

import argparse
from array import array
from collections import deque
import json
import math
import os
from pathlib import Path
import selectors
import subprocess
import sys
import time

import cv2
from geometry_msgs.msg import Point, TransformStamped
import numpy as np
import rclpy
from rclpy.serialization import deserialize_message
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, CompressedImage, Image, PointCloud2
from std_msgs.msg import Header
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

from bridge import SENSOR_QOS
from fusion_tracker import EDGES, Projection, box_corners, extrinsic_matrix, load_extrinsics, save_extrinsics
from protocol import CAMERA_INFO, POINTS, RGB, STATUS, decompress_cloud, frames, unpack_cloud, unpack_rgb


GROUND, LEVEL, LIDAR, OPTICAL = 'uav_ground_frame', 'uav_stabilized_frame', 'livox_frame', 'd435i_color_optical_frame'
COLORS = {'fused': (0.20, 0.99, 0.46), 'lidar': (0.18, 0.85, 1.0), 'frustum': (1.0, 0.67, 0.19)}
SOURCES = {'fused': 'RGB+LiDAR', 'lidar': 'LiDAR-360', 'frustum': 'RGB-Frustum'}


def event(model, state, **fields):
    print(json.dumps(dict(model=model, state=state, **fields), allow_nan=False), flush=True)


def point(x, y, z):
    return Point(x=float(x), y=float(y), z=float(z))


def line_marker(header, name, key, lines, color, width):
    marker = Marker(header=header, ns=name, id=key, type=Marker.LINE_LIST, action=Marker.ADD)
    marker.pose.orientation.w, marker.scale.x = 1.0, width
    marker.color.r, marker.color.g, marker.color.b, marker.color.a = *color, 1.0
    marker.points = [point(*p) for line in lines for p in line]
    return marker


def track_markers(header, tracks, previous):
    markers = []
    current = {track['id'] for track in tracks}
    for identity in previous - current:
        markers += [Marker(header=header, ns=ns, id=identity, action=Marker.DELETE)
                    for ns in ('people_box', 'people_motion', 'people_label')]
    for track in tracks:
        identity, box, source = track['id'], np.array(track['box']), track['source']
        rgb = COLORS[source]
        corners = box_corners(box)
        outline = line_marker(header, 'people_box', identity,
                              [(corners[i], corners[j]) for i, j in EDGES], rgb, 0.027)
        arrow = Marker(header=header, ns='people_motion', id=identity, type=Marker.ARROW, action=Marker.ADD)
        arrow.pose.orientation.w = 1.0
        arrow.scale.x, arrow.scale.y, arrow.scale.z = 0.035, 0.075, 0.085
        arrow.color.r, arrow.color.g, arrow.color.b, arrow.color.a = *rgb, 1.0
        x, y, z, _, _, height, yaw, score = box
        vx, vy = track['vx'], track['vy']
        if math.hypot(vx, vy) < 0.12:
            vx, vy = .35 * math.cos(yaw), .35 * math.sin(yaw)
        arrow.points = [point(x, y, z), point(x + vx, y + vy, z)]
        label = Marker(header=header, ns='people_label', id=identity, type=Marker.TEXT_VIEW_FACING,
                       action=Marker.ADD)
        label.pose.position = point(x, y, z + height / 2 + .16)
        label.pose.orientation.w = 1.0
        label.scale.z = 0.16
        label.color.r, label.color.g, label.color.b, label.color.a = *rgb, 1.0
        label.text = f"#{identity} [{SOURCES[source]}] {score:.2f} | {track['distance_m']:.1f} m"
        for marker in (outline, arrow, label):
            marker.lifetime.nanosec = 600_000_000
            if track.get('predicted'):
                marker.color.a = 0.58
        markers += [outline, arrow, label]
    return MarkerArray(markers=markers), current


def aircraft_markers(stamp, camera):
    body_header = Header(stamp=stamp, frame_id=LIDAR)
    refs = [(.164, .154, -.06), (.164, -.154, -.06), (-.164, -.154, -.06), (-.164, .154, -.06)]
    segments = [(refs[0], refs[2]), (refs[1], refs[3]), ((0, 0, -.055), (.25, 0, -.055))]
    for x, y, z in refs:
        ring = [(x + .106 * math.cos(i * math.tau / 18), y + .106 * math.sin(i * math.tau / 18), z)
                for i in range(18)]
        segments.extend(zip(ring, ring[1:] + ring[:1]))
    result = [line_marker(body_header, 'p450_body', 0, segments, (.85, .88, 1.), .012)]
    if camera is not None and camera.k[0] > 0 and camera.k[4] > 0:
        depth = 1.8
        corners = np.array([[0., 0.], [camera.width, 0.], [camera.width, camera.height], [0., camera.height]])
        rays = cv2.undistortPoints(corners, np.array(camera.k).reshape(3, 3),
                                   np.array(camera.d) if len(camera.d) else None)[:, 0]
        rays = [(depth * x, depth * y, depth) for x, y in rays]
        segments = [((0, 0, 0), ray) for ray in rays] + list(zip(rays, rays[1:] + rays[:1]))
        view_header = Header(stamp=stamp, frame_id=OPTICAL)
        marker = line_marker(view_header, 'd435i_fov', 0, segments, (1., .67, .29), .015)
        marker.color.a = .72
        result.append(marker)
    return MarkerArray(markers=result)


def transform(parent, child, stamp, translation, rotation):
    result = TransformStamped(header=Header(stamp=stamp, frame_id=parent), child_frame_id=child)
    result.transform.translation.x, result.transform.translation.y, result.transform.translation.z = map(float, translation)
    xyzw = Rotation.from_matrix(rotation).as_quat()
    result.transform.rotation.x, result.transform.rotation.y, result.transform.rotation.z, result.transform.rotation.w = map(float, xyzw)
    return result


class Viewer:
    def __init__(self, node, telemetry):
        self.node = node
        self.telemetry = telemetry
        self.lidar = node.create_publisher(PointCloud2, '/p450_sensors/lidar', SENSOR_QOS)
        self.rgb = node.create_publisher(Image, '/p450_sensors/realsense/image_raw', SENSOR_QOS)
        self.camera_pub = node.create_publisher(CameraInfo, '/p450_sensors/realsense/camera_info', SENSOR_QOS)
        self.people = node.create_publisher(MarkerArray, '/p450_sensors/lidar_people', SENSOR_QOS)
        self.ego = node.create_publisher(MarkerArray, '/p450_sensors/uav_ego', SENSOR_QOS)
        self.broadcaster = TransformBroadcaster(node)
        self.camera = None
        self.pose = {'uav_height_m': 0., 'level_from_lidar': np.eye(3)}
        self.extrinsics = load_extrinsics()
        self.previous = set()
        self.overlay = {'yolo': True, 'projection': True, 'depth': False}
        self.clouds = deque(maxlen=4)
        self.latencies = {POINTS: deque(maxlen=30), RGB: deque(maxlen=45)}
        self.clock = deque(maxlen=12)
        self.last_remote_stamp = {}
        self.last_ego = 0.0

    def publish_tf(self, stamp):
        rotation, translation = extrinsic_matrix(self.extrinsics)
        self.broadcaster.sendTransform([
            transform(GROUND, LEVEL, stamp, (0, 0, self.pose['uav_height_m']), np.eye(3)),
            transform(LEVEL, LIDAR, stamp, (0, 0, 0), self.pose['level_from_lidar']),
            transform(LIDAR, OPTICAL, stamp, -rotation.T @ translation, rotation.T),
        ])

    def points(self, payload, stamp):
        data, metadata = unpack_cloud(payload)
        cloud = decompress_cloud(data)
        cloud.header.stamp = stamp
        if isinstance(metadata, list):
            tracks = [dict(id=i, box=box, source='lidar', vx=0., vy=0.,
                           distance_m=math.hypot(*box[:2])) for i, box in enumerate(metadata)]
        else:
            self.pose = metadata['pose']
            self.extrinsics = metadata.get('extrinsics') or self.extrinsics
            tracks = metadata['tracks_3d']
            self.clouds.append((cloud, metadata, time.monotonic()))
            event('tracks', 'updated', tracks_3d=tracks)
        self.publish_tf(stamp)
        self.lidar.publish(cloud)
        markers, self.previous = track_markers(cloud.header, tracks, self.previous)
        self.people.publish(markers)
        now = time.monotonic()
        if now - self.last_ego > .16:
            self.ego.publish(aircraft_markers(stamp, self.camera))
            self.last_ego = now
        return metadata if isinstance(metadata, dict) else {}

    def image(self, payload, stamp):
        cdr, metadata = unpack_rgb(payload)
        compressed = deserialize_message(cdr, CompressedImage)
        image = cv2.imdecode(np.frombuffer(compressed.data, dtype=np.uint8), cv2.IMREAD_COLOR)
        if image is None:
            return metadata
        self.annotate(image, metadata)
        height, width = image.shape[:2]
        self.publish_tf(stamp)
        header = Header(stamp=stamp, frame_id=OPTICAL)
        self.rgb.publish(Image(header=header, height=height, width=width,
                               encoding='bgr8', step=width * 3, data=array('B', image.tobytes())))
        if self.camera is not None:
            self.camera.header = header
            self.camera_pub.publish(self.camera)
        return metadata

    def annotate(self, image, metadata):
        if self.overlay['yolo']:
            for x1, y1, x2, y2, score, track_id in metadata.get('boxes_2d', []):
                cv2.rectangle(image, (x1, y1), (x2, y2), (135, 238, 138), 2)
                label = f'person {score:.2f}' if track_id < 0 else f'#{track_id} {score:.2f}'
                cv2.putText(image, label, (x1, max(15, y1 - 6)), cv2.FONT_HERSHEY_SIMPLEX,
                            .49, (135, 238, 138), 1, cv2.LINE_AA)
        if self.camera is None or not (self.overlay['projection'] or self.overlay['depth']):
            return
        recent = [item for item in self.clouds if time.monotonic() - item[2] < .27]
        if not recent:
            return
        rgb_stamp = metadata.get('stamp_s', 0)
        cloud, scene, _ = min(recent, key=lambda item: abs(
            (item[1].get('matched_rgb_s') or item[1]['stamp_s']) - rgb_stamp))
        reference = scene.get('matched_rgb_s') or scene['stamp_s']
        if abs(reference - rgb_stamp) > .20 and scene.get('matched_rgb_s') is not None:
            return
        calibrated = scene.get('extrinsics') or self.extrinsics
        projection = Projection(self.camera, calibrated, scene['pose'])
        if self.overlay['depth'] and cloud.point_step == 16 and cloud.width:
            xyz = np.frombuffer(cloud.data, dtype='<f4').reshape(-1, 4)[::max(1, cloud.width // 1900), :3]
            uv, depths = projection.project(xyz)
            keep = np.isfinite(uv).all(axis=1) & (uv >= 0).all(axis=1) & (uv < image.shape[1::-1]).all(axis=1)
            depth_colors = cv2.applyColorMap(np.clip(depths[keep] * 32, 0, 255).astype(np.uint8), cv2.COLORMAP_TURBO) if keep.any() else np.empty((0, 1, 3))
            for (u, v), color in zip(uv[keep].astype(int), depth_colors[:, 0]):
                cv2.circle(image, (u, v), 2, tuple(int(c) for c in color), -1)
        if self.overlay['projection']:
            for track in scene['tracks_3d']:
                box = np.array(track['box'])
                uv, _ = projection.project(box_corners(box))
                visible = np.isfinite(uv).all(axis=1)
                coords = np.nan_to_num(np.clip(uv, -12_000, 12_000)).astype(int)
                bgr = tuple(round(c * 255) for c in reversed(COLORS[track['source']]))
                for i, j in EDGES:
                    if visible[i] and visible[j]:
                        cv2.line(image, tuple(coords[i]), tuple(coords[j]), bgr, 2, cv2.LINE_AA)
                bounds = projection.bounds(box)
                if bounds is not None:
                    cv2.putText(image, f"#{track['id']}", tuple(bounds[:2].astype(int) + [1, 14]),
                                cv2.FONT_HERSHEY_SIMPLEX, .56, bgr, 2, cv2.LINE_AA)

    def publish(self, channel, payload):
        local_ns = time.time_ns()
        stamp = self.node.get_clock().now().to_msg()
        if channel in (POINTS, RGB):
            metadata = self.points(payload, stamp) if channel == POINTS else self.image(payload, stamp)
            if self.clock and 'sent_ns' in metadata:
                rtt, clock_delta = min(self.clock)
                capture_ns = metadata.get('aircraft_received_ns', metadata['sent_ns'])
                previous = self.last_remote_stamp.get(channel, capture_ns)
                self.last_remote_stamp[channel] = capture_ns
                self.latencies[channel].append(dict(
                    bridge_ms=max(0., (local_ns + clock_delta - metadata['sent_ns']) / 1e6),
                    aircraft_to_host_ms=max(0., (local_ns + clock_delta - capture_ns) / 1e6),
                    remote_interval_ms=(capture_ns - previous) / 1e6))
        elif channel == CAMERA_INFO:
            self.camera = deserialize_message(payload, CameraInfo)
            self.camera.header = Header(stamp=stamp, frame_id=OPTICAL)
            self.publish_tf(stamp)
            self.camera_pub.publish(self.camera)
        elif channel == STATUS:
            data = json.loads(payload)
            if data.get('model') == 'clock' and data.get('state') == 'pong':
                start = data['token']
                self.clock.append((local_ns - start, data['aircraft_ns'] - (local_ns + start) / 2))
                return
            samples = self.latencies.get({'cloud': POINTS, 'rgb': RGB}.get(data.get('model')))
            if samples:
                data.update({name: round(float(np.median([x[name] for x in samples])), 2) for name in samples[-1]})
                rtt, offset = min(self.clock)
                data['clock_rtt_ms'] = round(rtt / 1e6, 3)
                data['clock_offset_ms'] = round(offset / 1e6, 3)
            print(json.dumps(data), flush=True)
            data['received_at'] = local_ns / 1e9
            print(json.dumps(data), file=self.telemetry, flush=True)


def panel_command(line, viewer):
    if line in (b'start', b'stop', b'disconnect'):
        return line
    fields = json.loads(line)
    if not isinstance(fields, dict):
        raise ValueError('Expected a JSON control object')
    if fields.get('cmd') == 'set_overlay':
        viewer.overlay.update({key: fields[key] for key in viewer.overlay if isinstance(fields.get(key), bool)})
        return None
    if fields.get('cmd') == 'save_extrinsics':
        save_extrinsics(fields['extrinsics'])
        event('config_local', 'saved')
    if fields.get('cmd') == 'disconnect':
        return b'disconnect'
    return line


def connect(args, node):
    command = ['ssh', '-T', '-o', 'StrictHostKeyChecking=yes', '-o', 'BatchMode=yes',
               '-o', 'ConnectTimeout=5', '-o', 'ServerAliveInterval=5', '-o', 'ServerAliveCountMax=3',
               '-p', str(args.port), '-l', args.user]
    if args.identity:
        command.extend(['-o', 'IdentitiesOnly=yes', '-i', args.identity])
    command.extend(['--', args.host, 'exec "$HOME/MrJQ_develop/p450_perception/aircraft.sh"'])
    peer = subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE)
    log_dir = Path(__file__).resolve().parent / 'logs'
    log_dir.mkdir(exist_ok=True)
    buffer, commands = bytearray(), bytearray()
    last_packet = time.monotonic()
    next_ping = last_packet
    try:
        with (log_dir / 'model-status.jsonl').open('a', encoding='utf-8') as telemetry, \
                selectors.DefaultSelector() as selector:
            viewer = Viewer(node, telemetry)
            selector.register(peer.stdout, selectors.EVENT_READ, 'aircraft')
            selector.register(sys.stdin, selectors.EVENT_READ, 'panel')
            while node.context.ok():
                for descriptor, _ in selector.select(timeout=0.4):
                    chunk = os.read(descriptor.fd, 65536)
                    if descriptor.data == 'panel':
                        if not chunk:
                            event('session', 'disconnected')
                            return
                        commands.extend(chunk)
                        while (end := commands.find(b'\n')) >= 0:
                            line = bytes(commands[:end]).strip()
                            del commands[:end + 1]
                            if not line:
                                continue
                            try:
                                wire = panel_command(line, viewer)
                            except (TypeError, KeyError, ValueError, OSError) as error:
                                event('config_local', 'error', error=str(error))
                                continue
                            if wire is not None:
                                peer.stdin.write(wire + b'\n')
                                peer.stdin.flush()
                            if wire == b'disconnect':
                                event('session', 'disconnected')
                                return
                    else:
                        if not chunk:
                            raise RuntimeError(f'Aircraft disconnected (SSH {peer.wait(timeout=3)})')
                        last_packet = time.monotonic()
                        buffer.extend(chunk)
                        for channel, payload in frames(buffer):
                            viewer.publish(channel, payload)
                now = time.monotonic()
                if now - last_packet > 15:
                    raise RuntimeError('Aircraft stopped sending data')
                if now >= next_ping:
                    peer.stdin.write(json.dumps({'cmd': 'ping', 'token': time.time_ns()}).encode() + b'\n')
                    peer.stdin.flush()
                    next_ping = now + 2
    finally:
        if peer.poll() is None:
            try:
                peer.stdin.close()
                peer.wait(timeout=5)
            except (OSError, subprocess.TimeoutExpired):
                peer.terminate()
                try:
                    peer.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    peer.kill()
                    peer.wait()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('host')
    parser.add_argument('port', type=int)
    parser.add_argument('user')
    parser.add_argument('identity', nargs='?', default='')
    args = parser.parse_args()
    if args.host.startswith('-') or not args.host or not args.user or not 1 <= args.port <= 65535:
        parser.error('Invalid SSH address, port or user')
    rclpy.init(args=[])
    node = rclpy.create_node('p450_perception_view')
    try:
        connect(args, node)
    except (ValueError, RuntimeError, OSError, subprocess.TimeoutExpired) as error:
        event('session', 'error', error=str(error))
        return 1
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
