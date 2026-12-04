"""Workstation coordinator. File I/O and map processing stay off the Qt thread."""

from collections import deque
from dataclasses import asdict, dataclass
from pathlib import Path
import queue
import threading
import time

import numpy as np

from calibration_system.latest_slot import LatestSlot
from .object_fusion import (GlobalAirGroundObjectFuser, Observation, project_blindspot_to_camera,
                            project_uav_tracks, transformed_box, uav_observations, uav_optical_from_ground)
from .recorder import ReplayUavClient, SessionRecorder
from .registration import RegistrationEngine, VehicleStaticReference, inverse, transform_points, yaw_transform
from .uav_client import UavSnapshot
from .vehicle_inputs import VehicleSample
from .voxel_map import DynamicAwareVoxelMap


@dataclass(frozen=True)
class AlignmentProgress:
    active: bool = False
    percent: int = 0
    step_index: int = 0
    total_steps: int = 6
    title: str = '等待车端基准图'
    detail: str = ''
    tone: str = 'idle'
    elapsed_s: float = 0.0
    locked_age_s: float = 0.0


@dataclass(frozen=True)
class WorkbenchSnapshot:
    vehicle: VehicleSample = VehicleSample()
    uav: UavSnapshot = UavSnapshot()
    registration_state: str = 'WAITING'
    alignment: object = None
    map: object = None
    targets: tuple = ()
    world_from_ground: object = None
    trail: tuple = ()
    vehicle_projections: tuple = ()
    uav_projections: tuple = ()
    world_from_uav_optical: object = None
    diagnostic: str = ''
    vehicle_cloud_enabled: bool = True
    progress: AlignmentProgress = AlignmentProgress()


class FusionRuntime:
    def __init__(self, collector, registration=None):
        self.collector = collector
        self.registration = registration or RegistrationEngine()
        self.voxels = DynamicAwareVoxelMap()
        self.fuser = GlobalAirGroundObjectFuser()
        self.latest = LatestSlot()
        self.latest.put(WorkbenchSnapshot())
        self.client = None
        self.recorder = None
        self.commands = queue.SimpleQueue()
        self._stop = threading.Event()
        self._thread = None
        self._closed = False
        self._last_vehicle_stamp = None
        self._last_uav_stamp = None
        self._last_uav = ()
        self._trail = deque(maxlen=350)
        self._ceiling = None
        self._vehicle_cloud = True
        self._world_from_ground = self._world_from_uav_optical = None
        self._last_state = None
        self._last_recorded_vehicle = None
        self._last_replay = None
        self._replay_sample = None
        self._connect_started = None
        self._locked_since = None
        self._lock_duration_s = 0.0

    def start(self):
        if self._thread is None and not self._closed:
            self._thread = threading.Thread(target=self._run, name='AirGround fusion', daemon=True)
            self._thread.start()

    def command(self, operation, value=None):
        self.start()
        self.commands.put((operation, value))

    def _packet(self, *args):
        recorder = self.recorder
        if recorder is not None:
            recorder.packet(*args)

    def _reset_uav(self):
        self._last_uav_stamp = None
        self.registration.submap.frames.clear()
        self.registration.submap.canonical_from_odom = None
        self.registration.submap.reset_id = self.registration.submap.last_stamp = None
        self.registration.latest_pose = self.registration.last_valid = None
        self._reseed_alignment()

    def _reseed_alignment(self, initial=None, *, force=False):
        self.registration.reseed(initial, force=force)
        self.registration.search_attempts = 0
        self._locked_since = None
        self.voxels.clear_uav()
        self.fuser.invalidate_uav()
        self._trail.clear()
        self._world_from_ground = self._world_from_uav_optical = None
        self._last_uav = ()

    def _handle(self, command, value):
        if command == 'connect':
            replay = isinstance(value, ReplayUavClient) or isinstance(self.client, ReplayUavClient)
            if self.client:
                self.client.close()
            if replay:
                self.voxels = DynamicAwareVoxelMap()
                self.registration.reference = VehicleStaticReference()
                self.fuser = GlobalAirGroundObjectFuser()
                self._last_vehicle_stamp = self._last_replay = self._replay_sample = None
                self.latest.put(WorkbenchSnapshot())
            self._last_state = None
            self._connect_started = time.monotonic()
            self._locked_since = None
            self.client = value
            self.client._packet_sink = self._packet
            self._reset_uav()
            self.client.start()
        elif command == 'disconnect' and self.client:
            self._connect_started = None
            self._locked_since = None
            self.client.request_stop()
        elif command == 'uav' and self.client:
            self.client.send(value)
        elif command == 'stationary':
            self.registration.submap.stationary = bool(value)
            self._reset_uav()
        elif command == 'auto':
            self._reseed_alignment()
        elif command == 'coarse':
            self._reseed_alignment(yaw_transform(x=1.), force=bool(value))
        elif command == 'adjust':
            delta, force = value
            alignment = self.registration.alignment
            base = alignment.matrix if alignment else self.registration.manual
            current_force = alignment.mode == 'forced' if alignment else self.registration.force_manual
            if base is not None and not any(delta) and force == current_force:
                return
            initial = yaw_transform(*delta) @ (base if base is not None else np.eye(4))
            self._reseed_alignment(initial, force=force)
        elif command == 'clear':
            self.voxels.clear_uav()
        elif command == 'ceiling':
            self._ceiling = value
        elif command == 'camera' and self.collector:
            self.collector.camera = value
        elif command == 'record':
            if self.recorder:
                self.recorder.close()
            self.recorder = SessionRecorder(value) if value else None
            self._last_recorded_vehicle = None
        elif command == 'update_session' and self.collector:
            new_path = Path(value) if value else None
            if new_path != self.collector.session_path:
                self.collector.session_path = new_path
                self.collector.session = self.collector._session_qt = None
                self.collector.last_check = -float('inf')
        elif command == 'xsim' and self.collector:
            self.collector.prediction_path = Path(value) if value else None
        elif command == 'vehicle_cloud':
            self._vehicle_cloud = bool(value)
            if self.collector:
                self.collector.cloud_enabled = self._vehicle_cloud
            if not self._vehicle_cloud:
                self.voxels.set_foreground(None, 'vehicle')
        elif command == 'vehicle_filter' and self.collector and isinstance(value, dict):
            if 'lidar_conf' in value:
                self.collector.lidar_conf = float(value['lidar_conf'])
            if 'vision_conf' in value:
                self.collector.vision_conf = float(value['vision_conf'])
            if 'categories' in value:
                self.collector.allowed_categories = frozenset(value['categories'])
        elif (command == 'runtime' and self.collector
              and Path(value) != self.collector.runtime):
            from .vehicle_inputs import VehicleObservationCollector

            current = self.collector
            self.collector = VehicleObservationCollector(value, current.session_path, current.xsim_slot,
                                                        current.prediction_path, current.bev_path, current.qt_from_lidar)
            self.collector.camera = current.camera
            self.collector.cloud_enabled = self._vehicle_cloud
            self.collector.lidar_conf = current.lidar_conf
            self.collector.vision_conf = current.vision_conf
            self.collector.allowed_categories = current.allowed_categories

    def _run(self):
        diagnostic = ''
        try:
            while not self._stop.is_set():
                while not self.commands.empty():
                    operation, value = self.commands.get_nowait()
                    try:
                        self._handle(operation, value)
                        diagnostic = ''
                    except (OSError, ValueError, queue.Full) as failure:
                        diagnostic = str(failure)
                start = time.monotonic()
                try:
                    self._step(start, diagnostic)
                except (OSError, TypeError, ValueError, KeyError) as failure:
                    state = self.latest.read()
                    self.latest.put(WorkbenchSnapshot(vehicle=state.vehicle, uav=state.uav,
                                                      registration_state='DEGRADED', diagnostic=str(failure)))
                    self._reset_uav()
                self._stop.wait(max(.005, .080 - (time.monotonic() - start)))
        finally:
            if self.client:
                self.client.close()
            if self.recorder:
                self.recorder.close()
            self.registration.close()

    def _sample(self, now):
        if isinstance(self.client, ReplayUavClient):
            packet = self.client.vehicle_latest.read()
            if packet is None:
                return VehicleSample()
            if packet is not self._last_replay:
                received, arrays, meta = packet
                recorded_at = meta['sample_time']
                def playback_time(stamp):
                    return received + (stamp - recorded_at) / self.client.rate
                values = dict(meta['vehicle'])
                for name in ('stamp', 'image_stamp'):
                    if values[name] is not None:
                        values[name] = playback_time(values[name])
                values['observations'] = tuple(Observation(**dict(item, stamp=playback_time(item['stamp'])))
                                               for item in values['observations'])
                self._replay_sample = VehicleSample(**values, **arrays)
                self._last_replay = packet
            return self._replay_sample
        return self.collector.poll(now) if self.collector is not None else VehicleSample()

    def _record(self, vehicle, now):
        if self.recorder is None:
            return
        signature = vehicle.stamp, vehicle.image_stamp
        if signature == self._last_recorded_vehicle or signature == (None, None):
            return
        self._last_recorded_vehicle = signature
        arrays = {name: getattr(vehicle, name) for name in ('points', 'secondary', 'image', 'optical_from_lidar')
                  if getattr(vehicle, name) is not None}
        fields = {name: getattr(vehicle, name) for name in ('stamp', 'camera', 'image_stamp', 'k',
                                                           'distortion', 'detections', 'available', 'diagnostic',
                                                           'camera_size', 'camera_serial', 'image_serial')}
        fields['observations'] = [asdict(value) for value in vehicle.observations]
        self.recorder.vehicle(arrays, {'sample_time': now, 'vehicle': fields}, now)

    def _build_progress(self, now, uav):
        ref = self.registration.reference
        ref_req = max(1, ref.frames)
        ref_cur = ref_req if ref.ready else len(ref.pending)
        sub_cur = len(self.registration.submap.frames)
        attempts = self.registration.search_attempts
        elapsed = max(0.0, now - self._connect_started) if self._connect_started is not None else 0.0

        if self.registration.state == 'LOCKED' and uav.state == 'connected':
            if self._locked_since is None:
                self._locked_since = now
                self._lock_duration_s = elapsed
            locked_age = max(0.0, now - self._locked_since)
            aln = self.registration.alignment
            if aln is not None and aln.mode == 'forced':
                detail = '手动给定初值锁定'
            elif aln is not None:
                detail = f'残差 {aln.residual_m * 100:.1f} cm · 内点 {aln.inlier_ratio:.0%} · 用时 {self._lock_duration_s:.1f}s'
            else:
                detail = '已锁定'
            return AlignmentProgress(
                active=locked_age <= 2.4, percent=100, step_index=6, total_steps=6,
                title='步骤 6/6 · 空地全局点云配准已锁定', detail=detail,
                tone='locked', elapsed_s=elapsed, locked_age_s=locked_age,
            )

        self._locked_since = None
        if uav.state == 'disconnect':
            if not ref.ready:
                pct = int(round(100 * ref_cur / ref_req))
                return AlignmentProgress(
                    active=True, percent=pct, step_index=0, total_steps=6,
                    title=f'正在建立车端静态基准图 ({ref_cur}/{ref_req} 帧)…',
                    detail='保持车端静止 · 约 0.6s 完成地面拟合与法向提取',
                    tone='working', elapsed_s=0.0,
                )
            n_pts = len(ref.target) if ref.target is not None else 0
            return AlignmentProgress(
                active=False, percent=100, step_index=0, total_steps=6,
                title='车端基准图就绪 · 等待连接飞机',
                detail=f'车端基准体素已建立 ({n_pts} 点)' if n_pts else '车端基准体素已建立',
                tone='idle',
            )
        if uav.state == 'error':
            return AlignmentProgress(
                active=True, percent=0, step_index=1, total_steps=6,
                title='无人机连接异常或已断开',
                detail=(uav.message or '请检查网络与飞机电源状态')[:76],
                tone='warn', elapsed_s=elapsed,
            )
        if uav.state == 'connecting':
            pct = 8 + min(14, int(elapsed * 5.0))
            return AlignmentProgress(
                active=True, percent=pct, step_index=1, total_steps=6,
                title='步骤 1/6 · 正在建立飞机 SSH 通道与唤醒机载驱动…',
                detail=f'已等待 {elapsed:.1f}s · 正在启动机载 Mid-360 与 D435i',
                tone='working', elapsed_s=elapsed,
            )
        if uav.cloud is None:
            pct = 24 + min(16, int(elapsed * 4.0))
            rtt = f' · RTT {uav.rtt_ms:.1f}ms' if uav.rtt_ms is not None else ''
            return AlignmentProgress(
                active=True, percent=pct, step_index=2, total_steps=6,
                title='步骤 2/6 · 通道已建立 · 等待机载首帧点云与时钟同步…',
                detail=f'已用时 {elapsed:.1f}s{rtt}',
                tone='working', elapsed_s=elapsed,
            )
        if sub_cur == 0:
            pct = 42 + min(16, int(elapsed * 3.5))
            sync_str = '时钟已同步' if uav.cloud.clock_synchronized else '时钟对齐中'
            return AlignmentProgress(
                active=True, percent=pct, step_index=3, total_steps=6,
                title='步骤 3/6 · 机载点云已到达 · FAST-LIO 惯导初始化中…',
                detail=f'单帧 {len(uav.cloud.value)} 点 · {sync_str} · 已用时 {elapsed:.1f}s',
                tone='working', elapsed_s=elapsed,
            )
        if not ref.ready or sub_cur < 2:
            pct = 60 + int(8 * ref_cur / ref_req + 8 * min(sub_cur, 2) / 2)
            return AlignmentProgress(
                active=True, percent=pct, step_index=4, total_steps=6,
                title=f'步骤 4/6 · 累积初始配准子图 (车端 {ref_cur}/{ref_req} · 机载 {sub_cur}/2 帧)…',
                detail=f'已用时 {elapsed:.1f}s · 即将开始全局搜索',
                tone='working', elapsed_s=elapsed,
            )
        pct = min(95, 78 + min(10, sub_cur) + min(7, attempts * 2))
        if self.registration.state == 'DEGRADED':
            return AlignmentProgress(
                active=True, percent=pct, step_index=5, total_steps=6,
                title='步骤 5/6 · 机载里程计短暂间隔 · 自动重连对齐中…',
                detail=f'已用时 {elapsed:.1f}s · 子图 {sub_cur} 帧',
                tone='warn', elapsed_s=elapsed,
            )
        extra = ' · 若场景对称可点“车前同向快锁”引导' if elapsed > 7.5 else ' · 对准车前共视墙角可更快锁定'
        return AlignmentProgress(
            active=True, percent=pct, step_index=5, total_steps=6,
            title=f'步骤 5/6 · 全局 BBS3D + ICP 位姿对齐求解中 (第 {max(1, attempts)} 轮 · 子图 {sub_cur} 帧)…',
            detail=f'已用时 {elapsed:.1f}s{extra}',
            tone='working', elapsed_s=elapsed,
        )

    def _step(self, now, hint):
        vehicle = self._sample(now)
        self._record(vehicle, now)
        uav = self.client.latest.read() if self.client else UavSnapshot()
        hello = (uav.statuses or {}).get('session', {})
        settings = ((uav.statuses or {}).get('config', {}).get('settings') or hello.get('settings') or {})
        if (uav.state == 'connected' and 'registration_cloud' in hello.get('capabilities', ())
                and not settings.get('map_stream') and self._last_state != 'connected'):
            self.client.send({'cmd': 'set_config', 'map_stream': True})
        if uav.state in ('disconnect', 'error') and self._last_state == 'connected':
            self._reset_uav()
        self._last_state = uav.state
        reference = self.registration.reference
        new_vehicle = vehicle.points is not None and vehicle.stamp != self._last_vehicle_stamp
        if new_vehicle:
            self._last_vehicle_stamp = vehicle.stamp
            if not reference.ready:
                reference.add(vehicle.points, [item.box for item in vehicle.observations], vehicle.secondary)
                if reference.ready:
                    self.voxels.ingest(reference.points, 'vehicle', now)
        self.registration.tick(now)
        current = uav.cloud if uav.state == 'connected' else None
        new_frame = current is not None and current.source_stamp_ns != self._last_uav_stamp
        transform = None
        if new_frame:
            self._last_uav_stamp = current.source_stamp_ns
            transform = self.registration.add_uav(current, now)
        if self.registration.state != 'LOCKED':
            if self._world_from_ground is not None:
                self.voxels.clear_uav()
                self._trail.clear()
            self._world_from_ground = self._world_from_uav_optical = None
            self._last_uav = ()
            self.fuser.invalidate_uav()
        if self.registration.state == 'LOCKED' and transform is not None:
            self._world_from_ground = transform
            optical = uav_optical_from_ground(current.metadata)
            self._world_from_uav_optical = transform @ inverse(optical) if optical is not None else None
            if self._world_from_uav_optical is not None:
                self._world_from_uav_optical.setflags(write=False)
            height = current.metadata.get('pose', {}).get('uav_height_m', 0.)
            self._trail.append(tuple((transform[:3, 3] + transform[:3, 2] * height).tolist()))
            if current.clock_synchronized or isinstance(self.client, ReplayUavClient):
                self._last_uav = uav_observations(current, transform, uav.rgb, uav.camera)
        observations = weak_observations = ()
        if reference.ready:
            from dataclasses import replace

            observations = tuple(replace(item, box=transformed_box(item.box, reference.world_from_lidar))
                                 for item in vehicle.observations)
            weak_observations = tuple(replace(item, box=transformed_box(item.box, reference.world_from_lidar))
                                      for item in vehicle.weak_observations)
        targets = self.fuser.update(observations, self._last_uav, now, weak_vehicle=weak_observations)
        active_boxes = [target.box for target in targets]
        if new_vehicle and reference.ready:
            cloud = transform_points(reference.world_from_lidar, vehicle.points)
            self.voxels.set_foreground(cloud, 'vehicle', active_boxes)
        elif vehicle.stamp is None or now - vehicle.stamp > .65:
            self.voxels.set_foreground(None, 'vehicle')
        if reference.ready and transform is not None:
            raw_boxes = tuple(track['box'] for track in current.metadata.get('tracks_3d', ())
                              if len(track.get('box', ())) >= 7)
            self.voxels.ingest(transform_points(transform, current.value), 'uav', now,
                               (*active_boxes, *(transformed_box(box, transform) for box in raw_boxes)))
        previous = self.latest.read().map
        view_key = (self._ceiling, self._vehicle_cloud)
        if previous is None or previous.revision != self.voxels.revision or getattr(self, '_shown_view_key', None) != view_key:
            previous = self.voxels.snapshot(self._ceiling, self._vehicle_cloud)
            self._shown_view_key = view_key
        overlays = []
        size = vehicle.projection_size
        if reference.ready and size:
            optical = vehicle.optical_from_lidar @ inverse(reference.world_from_lidar)
            for target in targets:
                projection = project_blindspot_to_camera(target, optical, vehicle.k,
                                                          vehicle.distortion, size)
                if projection is not None:
                    overlays.append((target.identity, target.role, target.distance_m, projection))
        if getattr(self, '_uav_projection_key', None) != (uav.state, id(uav.cloud), id(uav.rgb), id(uav.camera)):
            self._uav_projection_key = (uav.state, id(uav.cloud), id(uav.rgb), id(uav.camera))
            self._uav_projections = project_uav_tracks(uav) if uav.state == 'connected' else ()
        if self.recorder is not None and self.recorder.error:
            hint = self.recorder.error
        ground = self._world_from_ground
        if ground is not None:
            ground.setflags(write=False)
        progress = self._build_progress(now, uav)
        self.latest.put(WorkbenchSnapshot(
            vehicle=vehicle, uav=uav, registration_state=self.registration.state,
            alignment=self.registration.alignment, map=previous, targets=targets, world_from_ground=ground,
            trail=tuple(self._trail), vehicle_projections=tuple(overlays), uav_projections=self._uav_projections,
            world_from_uav_optical=self._world_from_uav_optical, diagnostic=hint,
            vehicle_cloud_enabled=self._vehicle_cloud, progress=progress,
        ))

    def close(self, timeout=8.):
        if self._closed:
            return
        self._closed = True
        self._stop.set()
        if self._thread:
            self._thread.join(timeout)
        else:
            self.registration.close()
