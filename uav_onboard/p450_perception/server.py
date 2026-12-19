"""Aircraft-side sensor processing and control over one SSH connection."""

from array import array
from collections import deque
from dataclasses import asdict, replace
import json
import os
import sys
import threading
import time

import cv2
import numpy as np
from nav_msgs.msg import Odometry
from rclpy import create_node, init, try_shutdown
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.serialization import serialize_message
from sensor_msgs.msg import CameraInfo, CompressedImage, Image, Imu, PointCloud2, PointField

from bridge import SENSOR_QOS, bgr_image
from centerpoint import CenterPointPerson
from dataset_recorder import UavDatasetRecorder
from fusion_tracker import (CrossModalFuser, GeometricClusterAssistor, Projection, Track3DManager,
                            load_extrinsics, save_extrinsics)
from lio_bridge import (SECOND, LioBridge, RawScan, ScanReference, body_from_ground, inverse, stamp_ns,
                        transform_points)
from models import PointPillarsPerson, YoloPerson, lidar_xyzi
from pointcloud_prep import GroundCloud, stamp_seconds
from protocol import (CAMERA_INFO, POINTS, PROTOCOL_MINOR, RGB, STATUS, VERSION,
                      compress_cloud, encode, pack_cloud, pack_rgb)
from settings import Settings


POINT_FIELDS = [PointField(name=name, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                for i, name in enumerate(('x', 'y', 'z', 'intensity'))]


class Output:
    def __init__(self, node, stream):
        self.node = node
        self.stream = stream
        self.cv = threading.Condition()
        self.pending = {}
        self.stopping = False
        self.credits_limit = 0
        self.next_points_seq = 0
        self.sent_points_seq = 0
        self.acked_points_seq = 0
        self.last_ack_mono = time.monotonic()

    def alloc_points_seq(self):
        with self.cv:
            self.next_points_seq += 1
            return self.next_points_seq

    def set_credits(self, limit):
        with self.cv:
            self.credits_limit = max(0, int(limit))
            self.acked_points_seq = self.sent_points_seq
            self.last_ack_mono = time.monotonic()
            self.cv.notify_all()

    def ack_points(self, seq):
        with self.cv:
            if seq > self.acked_points_seq:
                self.acked_points_seq = seq
            self.last_ack_mono = time.monotonic()
            self.cv.notify_all()

    def _points_allowed(self, now):
        if self.credits_limit <= 0:
            return True
        if (self.sent_points_seq - self.acked_points_seq) < self.credits_limit:
            return True
        # Fail-safe release after 2.2s if an ACK was lost so stream never deadlocks
        if now - self.last_ack_mono > 2.2:
            self.acked_points_seq = self.sent_points_seq
            self.last_ack_mono = now
            return True
        return False

    def _has_sendable(self):
        if self.stopping:
            return True
        if not self.pending:
            return False
        if any(k != POINTS for k in self.pending):
            return True
        return self._points_allowed(time.monotonic())

    def submit(self, channel, payload, key=None, points_seq=None):
        with self.cv:
            self.pending[key if key is not None else channel] = (channel, payload, points_seq)
            self.cv.notify()

    def status(self, name, state, **data):
        self.submit(STATUS, json.dumps(dict(model=name, state=state, **data)).encode(), key=name)

    def send(self):
        try:
            while True:
                with self.cv:
                    self.cv.wait_for(self._has_sendable, timeout=0.25)
                    if self.stopping:
                        return
                    now = time.monotonic()
                    allow_pts = self._points_allowed(now)
                    messages = []
                    for k in list(self.pending.keys()):
                        if k == POINTS and not allow_pts:
                            continue
                        ch, payload, pseq = self.pending.pop(k)
                        if ch == POINTS and pseq is not None:
                            self.sent_points_seq = max(self.sent_points_seq, pseq)
                        messages.append((ch, payload))
                if not messages:
                    continue
                for channel, payload in messages:
                    self.stream.write(encode(channel, payload))
                self.stream.flush()
        except (BrokenPipeError, OSError, ValueError) as error:
            print(f'Aircraft stream closed: {error}', file=sys.stderr)
            self.node.context.try_shutdown()

    def close(self):
        with self.cv:
            self.stopping = True
            self.cv.notify_all()


class Worker:
    def __init__(self, name, model_factory, processor, output, settings):
        self.name = name
        self.model_factory = model_factory
        self.processor = processor
        self.output = output
        self.cv = threading.Condition()
        self.frame = None
        self.settings = settings
        self.closed = False
        self.thread = threading.Thread(target=self.run, daemon=True, name=name)
        self.thread.start()

    def submit(self, frame):
        self.submit_at(frame, time.monotonic(), time.time_ns())

    def submit_at(self, frame, received, received_ns):
        with self.cv:
            self.frame = (frame, received, received_ns)
            self.cv.notify()

    def configure(self, settings):
        with self.cv:
            self.settings = settings
            self.cv.notify()

    def close(self):
        with self.cv:
            self.closed = True
            self.cv.notify()

    def run(self):
        model = None
        selection = None
        settings = None
        state = 'preview'
        frames = 0
        elapsed = {}
        last_report = time.monotonic()
        self.output.status(self.name, state)
        try:
            while True:
                with self.cv:
                    self.cv.wait_for(lambda: self.frame is not None or self.settings is not settings or self.closed)
                    if self.closed:
                        break
                    frame, self.frame = self.frame, None
                    settings = self.settings
                backend = getattr(settings, f'{self.name}_backend', 'ground')
                active = settings.enabled and self.model_factory is not None
                choice = (active, backend)
                if choice != selection:
                    selection = choice
                    frames = 0
                    elapsed.clear()
                    last_report = time.monotonic()
                    state = 'preview'
                    if model is not None:
                        model.close()
                        model = None
                    if active:
                        self.output.status(self.name, 'loading', backend=backend)
                        try:
                            model = self.model_factory(backend)
                            state = 'running'
                        except Exception as error:
                            state = 'error'
                            self.output.status(self.name, state, backend=backend, error=str(error))
                    if state != 'error':
                        self.output.status(self.name, state, backend=backend)
                if frame is None:
                    continue
                try:
                    start = time.monotonic()
                    processing_settings = settings
                    if state == 'error' and self.model_factory is not None:
                        processing_settings = replace(settings, enabled=False)
                    measurements = self.processor(*frame, model, processing_settings, self.output)
                    measurements['process_ms'] = (time.monotonic() - start) * 1000
                    if state == 'error' and self.model_factory is None:
                        state = 'preview'
                except Exception as error:
                    if state != 'error':
                        print(f'{self.name} processing failed: {error}', file=sys.stderr)
                        self.output.status(self.name, 'error', backend=backend, error=str(error))
                    state = 'error'
                    if model is not None:
                        model.close()
                        model = None
                    continue
                count = measurements.pop('detections')
                extras = measurements.pop('extras', {})
                for key, duration in measurements.items():
                    elapsed[key] = elapsed.get(key, 0) + duration
                frames += 1
                now = time.monotonic()
                if now - last_report >= 1:
                    if state != 'error':
                        self.output.status(self.name, state, backend=backend, detections=count,
                                           fps=round(frames / (now - last_report), 2), **extras,
                                           **{key: round(value / frames, 2) for key, value in elapsed.items()})
                    frames = 0
                    elapsed.clear()
                    last_report = now
        finally:
            if model is not None:
                model.close()


class Perception:
    def __init__(self, with_lio=False):
        self.lio = LioBridge() if with_lio else None
        self.camera = None
        self.camera_lock = threading.Lock()
        self.rgb_frames = deque(maxlen=8)
        self.cloud = GroundCloud()
        self.geometry = GeometricClusterAssistor()
        self.fuser = CrossModalFuser()
        self.tracker = Track3DManager()
        self.lidar_worker = None
        self.result_lock = threading.Lock()
        self.latest_result = None
        self.latest_det_detail = None
        self.recorder = UavDatasetRecorder()
        self._last_rec_report = 0.0
        self._rec_err_reported = False

    def camera_info(self, camera, output):
        with self.camera_lock:
            self.camera = camera
        output.submit(CAMERA_INFO, serialize_message(camera))

    def on_odometry(self, msg):
        if self.lio is None:
            return
        sample = self.lio.add_odometry(msg)
        if sample is not None and self.recorder.active:
            self.recorder.record_odometry(
                sample.stamp, sample.reset_id, sample.position, sample.quaternion, sample.velocity
            )

    def imu(self, frame):
        acceleration, angular = frame.linear_acceleration, frame.angular_velocity
        raw_acc = (acceleration.x, acceleration.y, acceleration.z)
        raw_gyro = (angular.x, angular.y, angular.z)
        if self.recorder.active:
            self.recorder.record_imu(stamp_ns(frame.header), time.monotonic_ns(), raw_gyro, raw_acc)
        acc, gyro = raw_acc, raw_gyro
        if self.lio is not None:
            lidar_from_body = self.lio.body_from_lidar[:3, :3].T
            acc, gyro = lidar_from_body @ acc, lidar_from_body @ gyro
        self.cloud.attitude.push(stamp_seconds(frame.header), time.monotonic(), acc, gyro)

    def color_frame(self, frame, receipt, received_ns, model, settings, output):
        want_record_rgb = self.recorder.wants_rgb_now(receipt)
        if not settings.rgb_stream and model is None and not want_record_rgb:
            return dict(detections=0, inference_ms=0.0, encode_ms=0.0)
        image = bgr_image(frame)
        start = time.monotonic()
        boxes = model.detect(image, settings.rgb_conf) if model else []
        inferred = time.monotonic()
        infer_ms = (inferred - start) * 1000
        stamp = stamp_seconds(frame.header)
        with self.camera_lock:
            self.rgb_frames.append((stamp, receipt, boxes))
        if want_record_rgb:
            self.recorder.record_rgb(image, stamp, receipt, boxes, infer_ms)
        if not settings.rgb_stream:
            return dict(detections=len(boxes), inference_ms=infer_ms, encode_ms=0.0)
        ok, jpeg = cv2.imencode('.jpg', image, [cv2.IMWRITE_JPEG_QUALITY, 80])
        if not ok:
            raise RuntimeError('Could not encode RealSense RGB')
        compressed = CompressedImage(header=frame.header, format='jpeg', data=array('B', jpeg.tobytes()))
        output.submit(RGB, pack_rgb(serialize_message(compressed), {
            'boxes_2d': [list(box) + [-1] for box in boxes], 'stamp_s': stamp,
            'inference_ms': round(infer_ms, 2), 'aircraft_received_ns': received_ns,
            'sent_ns': time.time_ns(),
        }))
        return dict(detections=len(boxes), inference_ms=infer_ms,
                    encode_ms=(time.monotonic() - inferred) * 1000)

    def prepare_frame(self, frame, receipt, received_ns, _, settings, output):
        start = time.monotonic()
        if self.lio is not None:
            raw = RawScan.from_serialized(frame)
        else:
            pts4 = lidar_xyzi(frame, normalize=False)
            pts5 = np.zeros((len(pts4), 5), dtype=np.float32)
            pts5[:, :4] = pts4
            f_ns = stamp_ns(frame.header)
            raw = RawScan(frame.header, pts4, frame.width * frame.height, f_ns, pts5, f_ns)
        stamp = raw.end_ns / SECOND
        points = self.cloud.process(raw.points, stamp, receipt, settings.sweeps, settings.ceiling_z)
        reference = ScanReference(raw.end_ns, receipt, received_ns, points.pose)
        if self.lio is not None:
            self.lio.add_raw(reference)
        prepared = time.monotonic()
        self.lidar_worker.submit_at((points, settings, reference), receipt, received_ns)
        tracks = []
        with self.camera_lock:
            nearest_rgb = self.closest_rgb(receipt)
        with self.result_lock:
            result = self.latest_result if settings.enabled else None
        if result and (receipt - result[1] > .55 or result[3] != settings.lidar_backend):
            result = None
        if result:
            tracks = result[0]
            delta = result[2] - points.pose['heading_rad']
            if abs(delta) > .005:
                tracks = [self.reorient(track, delta) for track in tracks]

        view = points.single
        full_deskewed = None
        registration_cloud = False
        odom_meta = None
        if settings.map_stream and self.lio is not None:
            sample = self.lio.select_scan(receipt)
            if sample is not None:
                deskewed, odometry, reference = sample
                ground_transform = body_from_ground(self.lio.body_from_lidar, reference.pose)
                view = lidar_xyzi(deskewed, normalize=False)
                view[:, :3] = transform_points(inverse(ground_transform), view[:, :3])
                if self.recorder.active:
                    full_deskewed = view.copy()
                if settings.map_ceiling_z is not None:
                    view = view[view[:, 2] <= settings.map_ceiling_z]
                registration_cloud = True
                odom_meta = self.lio.metadata(odometry, ground_transform, reference.pose['imu_valid'])
                tracks = self.lio.move_tracks(result, odometry, ground_transform)
                with self.camera_lock:
                    nearest_rgb = self.closest_rgb(reference.receipt)
            else:
                odometry = self.lio.fallback_odometry(raw.end_ns)
                if odometry is not None:
                    ground_transform = body_from_ground(self.lio.body_from_lidar, reference.pose)
                    lvl = np.asarray(reference.pose['level_from_lidar'], dtype=np.float32)
                    view = np.asarray(raw.points, dtype=np.float32).copy()
                    view[:, :3] = view[:, :3] @ lvl.T
                    view[:, 2] += float(reference.pose['uav_height_m'])
                    if self.recorder.active:
                        full_deskewed = view.copy()
                    if settings.map_ceiling_z is not None:
                        view = view[view[:, 2] <= settings.map_ceiling_z]
                    odom_meta = self.lio.metadata(odometry, ground_transform, reference.pose['imu_valid'])
                    odom_meta['lio_interpolated'] = True
                    tracks = self.lio.move_tracks(result, odometry, ground_transform)
                else:
                    odom_meta = {'valid': False, 'reset_id': self.lio.reset_id, 'degenerated': False}
        elif self.recorder.active:
            full_deskewed = points.single.copy()

        point_stamp_ns = odometry.stamp if registration_cloud else raw.end_ns
        if self.recorder.active:
            self._rec_err_reported = False
            with self.result_lock:
                det_detail = dict(self.latest_det_detail) if (settings.enabled and self.latest_det_detail) else {}
            online_det = {
                'enabled': bool(settings.enabled),
                'tracks_3d': tracks,
                'matched_rgb_stamp_s': nearest_rgb[0] if nearest_rgb else None,
                'yolo_boxes_2d': [list(b) for b in nearest_rgb[2]] if nearest_rgb else [],
                **det_detail,
            }
            raw_5d = raw.points_5d if raw.points_5d is not None else raw.points
            self.recorder.record_lidar_scan(
                raw_5d,
                full_deskewed,
                raw.end_ns,
                point_stamp_ns,
                reference.pose,
                odom_meta,
                online_det,
                raw_base_ns=raw.base_ns,
            )
            now_mono = time.monotonic()
            if now_mono - self._last_rec_report >= 0.8:
                self._last_rec_report = now_mono
                st = self.recorder.status_dict()
                output.status('recorder', st.pop('state'), **st)
        elif self.recorder.last_error and not self._rec_err_reported:
            self._rec_err_reported = True
            st = self.recorder.status_dict()
            output.status('recorder', st.pop('state'), **st)

        if settings.max_cloud_points is not None and len(view) > settings.max_cloud_points:
            step = max(1, len(view) // settings.max_cloud_points)
            view = view[::step][:settings.max_cloud_points]
        view = np.ascontiguousarray(view, dtype='<f4')
        if len(view):
            view = view.copy()
            view[:, :3] = np.rint(view[:, :3] * np.float32(256.0)) * np.float32(1.0 / 256.0)
        cloud = PointCloud2(header=raw.header, height=1, width=len(view), fields=POINT_FIELDS,
                            is_dense=True, point_step=16, row_step=len(view) * 16,
                            data=array('B', view.tobytes()))
        cloud.header.frame_id = 'uav_ground_frame'
        cloud.header.stamp.sec, cloud.header.stamp.nanosec = divmod(point_stamp_ns, SECOND)
        pseq = output.alloc_points_seq()
        metadata = {
            'pose': reference.pose, 'tracks_3d': tracks, 'extrinsics': settings.extrinsics,
            'stamp_s': point_stamp_ns / SECOND, 'matched_rgb_s': nearest_rgb[0] if nearest_rgb else None,
            'aircraft_received_ns': reference.received_ns, 'sent_ns': time.time_ns(),
            'sweep_points': len(points.sweeps), 'input_points': raw.count,
            'registration_cloud': registration_cloud, 'points_seq': pseq,
        }
        if odom_meta is not None:
            metadata['odom'] = odom_meta
        output.submit(POINTS, pack_cloud(compress_cloud(cloud), metadata), points_seq=pseq)
        return dict(detections=len(tracks), preprocess_ms=(prepared - start) * 1000,
                    encode_ms=(time.monotonic() - prepared) * 1000, extras={
                        'pose': reference.pose, 'sweeps': settings.sweeps, 'ceiling_z': settings.ceiling_z,
                        'input_points': raw.count, 'visible_points': len(view),
                        'sweep_points': len(points.sweeps), 'registration_cloud': registration_cloud,
                    })

    @staticmethod
    def reorient(track, delta):
        x, y = track['x'], track['y']
        vx, vy = track['vx'], track['vy']
        c, s = np.cos(delta), np.sin(delta)
        x, y = float(c*x - s*y), float(s*x + c*y)
        vx, vy = float(c*vx - s*vy), float(s*vx + c*vy)
        new = dict(track, x=x, y=y, yaw=track['yaw'] + delta, vx=vx, vy=vy,
                   bearing_deg=float(np.degrees(np.arctan2(y, x))))
        new['box'] = [new[key] for key in ('x', 'y', 'z', 'l', 'w', 'h', 'yaw', 'score')]
        return new

    def closest_rgb(self, receipt):
        return min((item for item in self.rgb_frames if abs(item[1] - receipt) < 0.17),
                   key=lambda item: abs(item[1] - receipt), default=None)

    def lidar_frame(self, frame, receipt, _, model, settings, output):
        points, capture_config, reference = frame
        inference_start = time.monotonic()
        if not settings.enabled:
            self.tracker.tracks.clear()
            with self.result_lock:
                self.latest_result = None
                self.latest_det_detail = None
            return dict(detections=0, inference_ms=0., fusion_ms=0.)

        threshold = min(0.18, settings.lidar_conf)
        boxes = model.detect_ground(points.sweeps, threshold) if model else []
        inferred = time.monotonic()
        infer_ms = (inferred - inference_start) * 1000
        geometry = self.geometry.detect(points.sweeps) if settings.geom_assist else []
        with self.camera_lock:
            camera = self.camera
            entry = self.closest_rgb(receipt)
        rgb = entry[2] if entry else []
        projection = (Projection(camera, capture_config.extrinsics, points.pose)
                      if camera is not None and camera.k[0] > 0 else None)
        proposals = self.fuser.detect(boxes, geometry, points.sweeps, rgb, projection,
                                      settings.lidar_conf, settings.rgb_conf, self.tracker.tracks)
        heading = points.pose['heading_rad']
        tracks = self.tracker.update(proposals, receipt, heading)
        raw_boxes_list = [np.asarray(b, dtype=float).round(4).tolist() for b in boxes]
        geom_boxes_list = [
            {'box': np.asarray(g.box, dtype=float).round(4).tolist(), 'strict': bool(g.strict)}
            for g in geometry
        ]
        with self.result_lock:
            self.latest_result = (tracks, receipt, heading, settings.lidar_backend, reference)
            self.latest_det_detail = {
                'lidar_backend': settings.lidar_backend,
                'lidar_conf': float(settings.lidar_conf),
                'raw_3d_boxes': raw_boxes_list,
                'geom_clusters': geom_boxes_list,
                'lidar_infer_ms': round(infer_ms, 2),
                'ref_end_ns': int(reference.end_ns),
            }
        return dict(detections=len(tracks), inference_ms=infer_ms,
                    fusion_ms=(time.monotonic() - inferred) * 1000,
                    queue_ms=(inference_start - receipt) * 1000)


def make_lidar(name):
    if name == 'geometric_only':
        return None
    return CenterPointPerson() if name == 'centerpoint' else PointPillarsPerson()


def command_server(node, output, workers, settings, perception=None):
    for line in sys.stdin:
        try:
            action = line.strip()
            if not action:
                continue
            if action in ('start', 'stop', 'disconnect'):
                command = action
                fields = {}
            else:
                fields = json.loads(action)
                if not isinstance(fields, dict):
                    raise ValueError('Expected a JSON control object')
                command = fields.pop('cmd', 'set_config')
            if command == 'disconnect':
                break
            if command in ('start', 'stop'):
                fields['enabled'] = command == 'start'
            elif command == 'ack':
                output.ack_points(int(fields.get('seq', 0)))
                continue
            elif command == 'ping':
                output.status('clock', 'pong', token=fields['token'], aircraft_ns=time.time_ns())
                continue
            elif command == 'set_record':
                try:
                    if perception is None:
                        raise ValueError('Recorder unavailable')
                    if fields.get('active'):
                        with perception.camera_lock:
                            cam_info = perception.camera
                        calib_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'calib')
                        st = perception.recorder.start(
                            str(fields.get('session_id', '')),
                            save_images=bool(fields.get('save_images', True)),
                            calib_dir=calib_dir,
                            camera_info=cam_info,
                            extrinsics=settings.extrinsics,
                        )
                    else:
                        st = perception.recorder.stop()
                    output.status('recorder', st.pop('state'), **st)
                except Exception as rec_err:
                    output.status(
                        'recorder',
                        'error',
                        session_id=str(fields.get('session_id', '')),
                        error=str(rec_err)[:240],
                    )
                continue
            elif command not in ('set_config', 'save_extrinsics'):
                raise ValueError(f'Unknown command: {command}')
            updated = settings.update(fields)
            if command == 'save_extrinsics' or ('extrinsics' in fields and command == 'set_config'):
                save_extrinsics(updated.extrinsics)
            settings = updated
            output.set_credits(settings.stream_credits)
            for worker in workers:
                worker.configure(settings)
            output.status('config', 'saved' if command == 'save_extrinsics' else 'applied',
                          settings=asdict(settings))
        except (ValueError, TypeError, KeyError, OSError) as error:
            output.status('config', 'error', error=str(error))
    node.context.try_shutdown()


def main():
    # Reserve a private copy of stdout exclusively for P45E packets.
    stream = os.fdopen(os.dup(sys.stdout.fileno()), 'wb', buffering=65536)
    os.dup2(sys.stderr.fileno(), sys.stdout.fileno())
    cv2.setNumThreads(1)
    init(args=[])
    node = create_node('p450_people_detection')
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    output = Output(node, stream)
    settings = Settings(extrinsics=load_extrinsics())
    with_lio = os.environ.get('P450_WITH_LIO') == '1'
    perception = Perception(with_lio)
    rgb = Worker('rgb', YoloPerson, perception.color_frame, output, settings)
    lidar = Worker('lidar', make_lidar, perception.lidar_frame, output, settings)
    perception.lidar_worker = lidar
    cloud = Worker('cloud', None, perception.prepare_frame, output, settings)
    if with_lio:
        from prometheus_msgs.msg import LivoxCustomMsg

        node.create_subscription(LivoxCustomMsg, '/livox/lidar', cloud.submit, SENSOR_QOS, raw=True)
        node.create_subscription(PointCloud2, '/cloud_registered_body', perception.lio.add_cloud, SENSOR_QOS)
        node.create_subscription(Odometry, '/Odometry', perception.on_odometry, SENSOR_QOS)
    else:
        node.create_subscription(PointCloud2, '/p450_capture/lidar', cloud.submit, SENSOR_QOS)
    node.create_subscription(Image, '/p450_capture/d435i/color/image_raw', rgb.submit, SENSOR_QOS)
    node.create_subscription(Imu, '/livox/imu', perception.imu, SENSOR_QOS)
    node.create_subscription(CameraInfo, '/p450_capture/d435i/color/camera_info',
                             lambda frame: perception.camera_info(frame, output), SENSOR_QOS)
    writer = threading.Thread(target=output.send, daemon=True)
    writer.start()
    output.status('session', 'connected', version=VERSION, protocol_minor=PROTOCOL_MINOR,
                  capabilities=['lio', 'registration_cloud', 'dataset_recorder'] if with_lio else ['dataset_recorder'],
                  settings=asdict(settings))
    rec_st = perception.recorder.status_dict()
    output.status('recorder', rec_st.pop('state'), **rec_st)
    threading.Thread(
        target=command_server,
        args=(node, output, (rgb, lidar, cloud), settings, perception),
        daemon=True,
    ).start()
    try:
        executor.spin()
    except (ExternalShutdownException, KeyboardInterrupt):
        pass
    finally:
        perception.recorder.stop()
        for worker in (cloud, lidar, rgb):
            worker.close()
        output.close()
        for thread in (cloud.thread, lidar.thread, rgb.thread, writer):
            thread.join(timeout=2)
        executor.shutdown()
        node.destroy_node()
        try_shutdown()


if __name__ == '__main__':
    main()
