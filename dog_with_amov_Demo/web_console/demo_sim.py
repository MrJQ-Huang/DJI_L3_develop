"""Deterministic synthetic survey yard, walking dog, flying P450 and moving returns."""

from math import sin, cos, pi, dist, atan2
import time
import numpy as np
from dog_perception.wire_stream import validate_control


def pose(x, y, z, yaw, roll=0, pitch=0):
    a, b, c = roll / 2, pitch / 2, yaw / 2
    return dict(
        xyz=[x, y, z],
        quat_xyzw=[
            sin(a) * cos(b) * cos(c) - cos(a) * sin(b) * sin(c),
            cos(a) * sin(b) * cos(c) + sin(a) * cos(b) * sin(c),
            cos(a) * cos(b) * sin(c) - sin(a) * sin(b) * cos(c),
            cos(a) * cos(b) * cos(c) + sin(a) * sin(b) * sin(c),
        ],
    )


class Demo:
    def __init__(self):
        self.cfg = dict(
            dog_detect_enabled=True,
            dog_model="pointpillars",
            dog_grid="320",
            dog_conf=0.3,
            dog_detect_hz=6,
            record_enabled=False,
            uav_link_enabled=True,
            uav_detect_enabled=True,
            uav_lidar_model="centerpoint",
            uav_conf=0.28,
            dog_max_points=20000,
            uav_max_points=12000,
            stream_hz=10,
            anchor_frozen=False,
            shared_map_enabled=True,
        )
        self.start = time.monotonic()
        self.lock = self.connect = self.loading = 0
        self.retries = self.seq = self.recorded = 0
        self.map_voxels = [4200, 2600]
        self.ds_state = "idle"
        self.ds_arm_until = 0.0
        self.ds_session_id = ""
        self.ds_save_images = True
        self.ds_dog_frames = 0
        self.ds_uav_frames = 0
        self.ds_error = ""
        self.sim_sessions = []
        self.reset()
        self.rng = r = np.random.default_rng(31)
        ground = r.uniform([-15, -11, 0], [15, 11, 0.01], (28000, 3))
        walls = []
        for x, y, w, h, z in [
            (-6, 5, 5, 3, 2.5),
            (6, 6, 6, 3, 3.2),
            (8, -4, 2, 3, 1.5),
            (-9, -4, 4, 2, 2),
            (-2, 10, 26, 0.1, 1.2),
        ]:
            q = r.uniform(-0.5, 0.5, (4400, 3))
            i = r.integers(0, 3, len(q))
            q[np.arange(len(q)), i] = r.choice([-0.5, 0.5], len(q))
            walls.append(q * [w, h, z] + [x, y, z / 2])
        self.yard = np.vstack([ground] + walls)
        r.shuffle(self.yard)

    def reset(self):
        self.paths = [[], []]
        self.distance = [0.0, 0.0]

    def control(self, obj):
        o = validate_control(obj)
        cmd = o.pop("cmd")
        now = time.monotonic()
        c = self.cfg
        if cmd == "clear_trails":
            self.reset()
        if cmd == "set_dog_config":
            for k, v in o.items():
                c[k if k == "record_enabled" else "dog_" + ("detect_enabled" if k == "enabled" else k)] = v
            if c["dog_model"] == "centerpoint":
                c["dog_grid"] = "320"
            if "model" in o or "grid" in o:
                self.loading = now + 0.65
        if cmd == "set_stream_budget":
            c.update(o)
        if cmd == "set_uav_config":
            for k, v in o.items():
                c[
                    "uav_"
                    + dict(enabled="detect_enabled", lidar_backend="lidar_model", lidar_conf="conf").get(k, k)
                ] = v
        if cmd == "reconnect_uav":
            c["uav_link_enabled"] = True
            self.retries += 1
            self.connect = now + 0.6
            self.lock = now + 1.5
        if cmd in ("realign", "coarse"):
            if cmd == "realign":
                c["anchor_frozen"] = False
            elif o.get("force"):
                c["anchor_frozen"] = True
            self.lock = now + (2 if cmd == "realign" else 0.3)
        if cmd == "set_anchor_lock":
            c["anchor_frozen"] = o.get("frozen", False)
        if cmd == "set_shared_map":
            c["shared_map_enabled"] = o.get("enabled", True)
        if cmd == "clear_shared_map":
            self.map_voxels = [0, 0]
        if cmd == "set_dataset_record":
            if o.get("active"):
                if not (c["uav_link_enabled"] and now >= self.connect):
                    self.ds_state = "error"
                    self.ds_error = "无人机未连接，无法开启双端同步采集"
                else:
                    tag = o.get("tag") or "capture"
                    self.ds_session_id = time.strftime("%Y%m%d_%H%M%S") + "_" + tag
                    self.ds_save_images = o.get("save_images", True)
                    self.ds_dog_frames = 0
                    self.ds_uav_frames = 0
                    self.ds_error = ""
                    self.ds_state = "arming"
                    self.ds_arm_until = now + 0.16
            else:
                if self.ds_state in ("arming", "recording") and self.ds_session_id:
                    d_mb = round(self.ds_dog_frames * 0.28, 2)
                    u_mb = round(self.ds_uav_frames * 0.24, 2)
                    self.sim_sessions.insert(
                        0,
                        dict(
                            session_id=self.ds_session_id,
                            has_dog=True,
                            has_uav=True,
                            dog_frames=self.ds_dog_frames,
                            uav_frames=self.ds_uav_frames,
                            dog_mb=d_mb,
                            uav_mb=u_mb,
                            total_mb=round(d_mb + u_mb, 2),
                        ),
                    )
                self.ds_state = "idle"

    def cloud(self, points, n):
        return points[self.rng.integers(0, len(points), n)] + self.rng.normal(0, 0.014, (n, 3))

    def frame(self):
        self.seq += 1
        c = self.cfg
        now = time.monotonic()
        t = now - self.start
        d = t * 0.16
        u = t * 0.24 + 0.4
        dog = pose(3 * sin(d), -2 * cos(d), 0.49 + 0.009 * sin(16 * t), atan2(2 * sin(d), 3 * cos(d)))
        fly = pose(
            4 * cos(u), 3 * sin(u), 3 + 0.35 * sin(t), atan2(3 * cos(u), -4 * sin(u)), 0.16 * sin(t), -0.12
        )
        link = c["uav_link_enabled"] and now >= self.connect
        aligned = link and now >= self.lock
        for i, p in enumerate([dog, fly] if aligned else [dog]):
            path = self.paths[i]
            if not path or dist(path[-1], p["xyz"]) > 0.03:
                if path:
                    self.distance[i] += dist(path[-1], p["xyz"])
                path.append(p["xyz"])
                del path[:-400]
            p["distance_m"] = self.distance[i]
        names = []
        angles = []
        for i, leg in enumerate(("fl", "fr", "hl", "hr")):
            a = t * 8 + (pi if i in (1, 2) else 0)
            names.extend(leg + "_" + k for k in ("hipx", "hipy", "knee"))
            lift = 0.32 * max(0, sin(a))
            angles.extend([0.04 * cos(a), -0.72 + 0.3 * cos(a) - lift / 2, 1.44 + lift])
        state = "paused" if not c["dog_detect_enabled"] else "loading" if now < self.loading else "running"
        active = link and c["uav_detect_enabled"]
        # Hold dog-only measurements between detector ticks, independently of display Hz.
        measured_t = int(t * c["dog_detect_hz"]) / c["dog_detect_hz"]
        dog_xy = [(2 * sin(0.46 * measured_t), 1), (-4, 2 * cos(0.39 * measured_t))]
        targets = []
        clouds = [self.yard]
        for i, (x, y) in enumerate(
            [(2 * sin(0.46 * t), 1), (-4, 2 * cos(0.39 * t)), (4, -2 * sin(0.36 * t))]
        ):
            clouds.append(self.rng.normal([x, y, 0.86], [0.13, 0.12, 0.43], (550, 3)))
            sd = [0.92, 0.74, 0][i]
            su = [0.89, 0, 0.68][i]
            a = state == "running" and sd > c["dog_conf"]
            b = aligned and active and su > c["uav_conf"]
            if a and not b:
                x, y = dog_xy[i]
            if a or b:
                targets.append(
                    dict(
                        id=101 + i,
                        role="CO_OBSERVED" if a and b else "VEHICLE_ONLY" if a else "UAV_BLIND_SPOT",
                        confidence=max(sd if a else 0, su if b else 0),
                        distance_m=dist([x, y], dog["xyz"][:2]),
                        speed_mps=[
                            0.92 * abs(cos(0.46 * t)),
                            0.78 * abs(sin(0.39 * t)),
                            0.72 * abs(cos(0.36 * t)),
                        ][i],
                        box_world=[x, y, 0.88, 0.65, 0.64, 1.76, 0],
                    )
                )
        pts = np.vstack(clouds)
        if c["record_enabled"]:
            self.recorded += 1
        if self.ds_state == "arming" and now >= self.ds_arm_until:
            self.ds_state = "recording"
        if self.ds_state == "recording":
            self.ds_dog_frames += 1
            if link:
                self.ds_uav_frames += 1
        ms = (58 if c["uav_lidar_model"] == "pointpillars" else 119) if active else None
        tele = dict(
            cpu_temp_c=72 + sin(t),
            cpu_load=2.5 + 0.2 * cos(t),
            dog_lidar_hz=10,
            pose_valid=True,
            battery_level=86,
            battery_voltage=52.4,
            uav_tcp_reachable=True,
            uav_reconnect_count=self.retries,
            uav_lidar_state="running" if active else "preview" if link else "paused",
            uav_lidar_backend=c["uav_lidar_model"],
            uav_lidar_fps=8 if active else 0,
            uav_infer_ms=ms,
            uav_rgb_state="running" if active else "paused",
            uav_odom_valid=link,
            uav_odom_degenerated=False,
            uav_clock_synced=link,
            uav_last_frame_age_s=0.03 if link else None,
            uav_input_points=21020 if link else 0,
            uav_rtt_ms=4 + sin(t) if link else None,
        )
        if c["shared_map_enabled"]:
            self.map_voxels[0] = min(36000, self.map_voxels[0] + 18)
            if aligned:
                self.map_voxels[1] = min(28000, self.map_voxels[1] + 14)
        reg_state = (
            ("ANCHORED" if c["anchor_frozen"] else "LOCKED") if aligned else "SEARCHING" if link else "WAITING"
        )
        meta = dict(
            seq=self.seq,
            active_config=c.copy(),
            dog_model_state=state,
            telemetry=tele,
            dog_pose_world=dog,
            dog_joint_states=[names, angles],
            dog_trail=self.paths[0][:],
            uav_pose_world=fly if aligned else None,
            uav_trail=self.paths[1][:] if aligned else [],
            fused_targets=targets,
            uav_state="connected" if link else "connecting" if c["uav_link_enabled"] else "paused",
            uav_rtt_ms=tele["uav_rtt_ms"],
            uav_infer_ms=ms,
            dog_infer_ms=(
                (218 if c["dog_model"] == "centerpoint" else 109 if c["dog_grid"] == "320" else 71)
                if state == "running"
                else None
            ),
            registration_state=reg_state,
            alignment=(
                dict(
                    mode="forced" if c["anchor_frozen"] else "auto",
                    anchored=True,
                    frozen=c["anchor_frozen"],
                    opportunistic_updates=3,
                    residual_cm=4 + 0.3 * sin(t),
                    inlier_ratio=0.91,
                )
                if aligned
                else None
            ),
            shared_map_voxels=dict(dog=self.map_voxels[0], uav=self.map_voxels[1]),
            uav_submap_frames=16 if aligned else 0,
            sim_recorded_frames=self.recorded,
            dataset_recorder=dict(
                state=self.ds_state,
                active=self.ds_state in ("arming", "recording"),
                session_id=self.ds_session_id,
                save_images=self.ds_save_images,
                handshake_ms=4.8 if self.ds_state == "recording" else 0.0,
                error=self.ds_error,
                dog=dict(
                    state=self.ds_state,
                    frames=self.ds_dog_frames,
                    bytes=int(self.ds_dog_frames * 290_000),
                    free_gb=178.0,
                    error=self.ds_error,
                ),
                uav=dict(
                    state="recording" if self.ds_state == "recording" else ("offline" if not link else "idle"),
                    frames=self.ds_uav_frames,
                    bytes=int(self.ds_uav_frames * 250_000),
                    free_gb=174.0,
                    error="",
                ),
            ),
        )
        return (
            self.cloud(pts, c["dog_max_points"]),
            self.cloud(pts, c["uav_max_points"] if aligned else 0),
            meta,
        )
