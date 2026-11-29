# Hesai AT128 integration

This directory contains the project-owned bridge around the vendor Hesai
SDK. The SDK itself is not committed because it is a local vendor payload.
The bridge owns UDP reception, SDK decoding and ROS 2 publishing in a process
separate from the Qt application.

## Local setup

Link the SDK installation into the project:

```bash
ln -sfn "$HOME/Downloads/HesaiLidar_SDK_2.0" SDK
./scripts/build.sh
```

The linked SDK must contain:

```text
SDK/driver/hesai_lidar_sdk.hpp
SDK/correction/angle_correction/
```

The GUI defaults match the verified AT128P setup:

| Setting | Value |
| --- | --- |
| Device IP | `192.168.1.202` |
| Host IP | `192.168.1.88` |
| PTC TCP port | `9347` (current bridge uses the cached correction file and does not open PTC) |
| UDP destination port | `2369` |
| UDP source port filter | `10000` |
| Point cloud topic | `/hesai/points` |
| Frame ID | `hesai_lidar` |

As verified on 2026-10-15, AT128P and the cameras share the switch connected
to `mgbe3_0`. The host remains `192.168.1.88/24`; the connected AT128P
(`AT37CB509C33CD54`, MAC `ec:9f:0d:0e:54:50`) was changed from
`192.168.1.201` to `192.168.1.202/24`. Its UDP destination is now
`192.168.1.88:2369`, source port `10000`, with VLAN disabled. PTC port
`9347` is reachable at `.202` after a sensor reboot. No additional host
address is needed: the existing camera subnet route handles this traffic.

This unit's own 47,176-byte angle correction was downloaded to
`SDK/correction/angle_correction/AT128P_AT37CB509C33CD54_Angle_Correction.dat`
and copied to the default `.202` correction path above. The previous file
was retained with suffix `.before_shared_switch_20261015`.

Clock synchronization needs a separate update for this shared-switch
topology: the installed AT128 gPTP master still uses `mgbe2_0`, and the
connected sensor currently reports no grandmaster. Successful UDP/point
cloud reception does not imply that PTP is locked. The earlier PTP results
in `PTP.md` describe the previous wiring and sensor.

For the previous THOR wiring, the AT128 was on `mgbe2_0` while cameras were on
`mgbe3_0`. NetworkManager profile `agps-at128` assigns `192.168.1.89/32` to
`mgbe2_0` and routes only `192.168.1.202/32` through it. Keep the camera
profile on `mgbe3_0`; the LiDAR sends UDP to `192.168.1.88:2369`.
Linux accepts that local destination on the LiDAR interface; the bridge
continues binding `192.168.1.88`. Do not also assign `.88` to `mgbe2_0`:
duplicate interface addresses prevent MVS from discovering the cameras.

Fetch this sensor's own angle correction file after building the driver:

```bash
docker exec agps /workspace/drivers/hesai_at128/build/at128_fetch_correction \
  192.168.1.202 \
  /workspace/drivers/hesai_at128/SDK/correction/angle_correction/AT128P_192.168.1.202_Angle_Correction.dat
```

The file lives in the local SDK link and is not committed to Git. Fetch it
again if the SDK location is replaced or the LiDAR unit is changed. The GUI
and `scripts/start.sh` use this path by default.

The GUI's LiDAR page starts `scripts/start.sh`, which uses a per-user,
per-port lock so two GUI windows cannot consume the same UDP stream. Stopping
the page terminates only this computer-side reader; it does not power off or
reconfigure the sensor.

The bridge publishes complete valid point clouds as ROS 2
`sensor_msgs/msg/PointCloud2`. The GUI receives a bounded binary XYZI preview
over a private Unix socket; SDK logs remain on child stdout. The Qt process
never imports ROS or the vendor SDK. Device and host addresses are passed explicitly. The default source-port
filter is `10000` so FTX and AT128 packets cannot be mixed on the same host;
set the optional fifth start-script argument to `0` to disable that filter.
PointCloud2 also retains `ring`, `confidence`, and per-point `timestamp`
fields for downstream tools.

## Relationship to the external ROS snapshot

The repository
`https://github.com/1314ybbb/lidar_radar_drive_ubuntu22.04` contains a
Hesai ROS 2 wrapper whose AT128 configuration is useful, but its README states
that it is based on `HesaiLidar_SDK_2.0` and it carries that SDK inside the
workspace. The local SDK used here is already version `2.0.12`, and the
decoder sources used by the two setups match. This project therefore keeps
the isolated bridge and adopts only the relevant AT128 settings and metadata
support; it does not download or vendor the full four-radar workspace.

## Manual smoke test

For hardware-clock synchronization with the six cameras, see
[THOR AT128P PTP setup and verification](PTP.md).

With no hardware, the following checks script and SDK startup behavior:

```bash
./scripts/build.sh
./scripts/start.sh 127.0.0.2 127.0.0.1 22369 \
  SDK/correction/angle_correction/AT128P_192.168.1.202_Angle_Correction.dat \
  10000
```

Without packets the SDK exits after the configured initialization timeout.
With the real sensor connected, start and stop the stream from the GUI LiDAR
page. The complete point cloud remains available on `/hesai/points`; the GUI
display defaults to a 12,000-point preview. The LiDAR page's point-mode
button switches between this preview and every valid point in a displayed
frame, without restarting acquisition. Both modes update the display at
up to 5 Hz; ROS publication and recording retain complete clouds at the
acquisition rate. The controller selects the startup mode with
`AT128_DISPLAY_MODE=all` (otherwise preview) and sends `A`/`P` over the
bridge's stdin for runtime changes. Other bridge users keep preview mode
by default. Full-cloud rendering also applies to the LiDAR rosbag view;
switching modes restarts its display subscriber, not rosbag playback.

### Non-blocking display pipeline

The SDK callback publishes the complete ROS cloud and hands display frames
to a separate output thread with a one-frame mailbox. A slow or disconnected
viewer cannot block the callback: socket writes time out, incomplete streams
are closed and reconnected, and outdated display frames are overwritten.
Only display frames may be skipped; no downsampling is added to ROS output.

The GUI creates a private `HESAI_PREVIEW_SOCKET` and a background receiver.
The binary v1 header is `<8sIIIId`: magic `AGPCPC01`, point count, raw count,
valid count, display mode (0 preview / 1 all), and processing Hz. It is followed
by point-count rows of little-endian float32 XYZI (16 bytes per point).
The receiver validates lengths and retains only the latest complete frame;
a GUI timer consumes that frame without JSON parsing or per-point Python lists.
Closing/stopping a controller terminates its receiver and removes its socket.
Standalone bridge users without that environment variable retain JSON Lines
output, now also emitted outside the SDK callback.

On the native desktop, Qt OpenGL renders point batches on the GPU using
the existing projection, intensity palette and mouse controls. No PyOpenGL
or pyqtgraph dependency is required. Headless runs use vectorized NumPy/QImage
rasterization instead of constructing hundreds of thousands of `QPointF`s.
Set `AGPS_POINTCLOUD_RENDERER=software` before launching the GUI to force that
fallback when diagnosing graphics-driver problems. The small-cloud painter
path used for radar detections remains available.

On THOR, native NVIDIA rendering was verified with AT128 and QT128 full clouds
(about 180k and 172k points). Representative full-canvas paint times fell from
628/574 ms to about 43/42 ms while processing remained approximately 10 Hz.
A deliberate two-second pause in the GUI event loop did not reduce QT128
processing from approximately 10 Hz. These are local short-run measurements,
not guaranteed timings for every scene or concurrent sensor workload.

## QT128 visualization

The LiDAR page's model selector supports AT128 and QT128. Stop live capture,
recording and playback before changing models. Network and calibration edits
are retained separately for each model during the current GUI session; the
selector does not change the FAST-Calib page's AT128 configuration.

QT128 defaults to device `192.168.1.201`, wildcard receive address `0.0.0.0`
(the device currently broadcasts), UDP `2368`, and source port `10000`.
See [QT128 network configuration](../../docs/network/qt128.md).
Its angle and firetime files are cached under `config/qt128/`, named after
device serial `QT39CF549239CE51`. Both were read from that device on
2026-10-19. Replace both files when changing units; never substitute AT128
corrections. The fetch helper supports read-only angle (0x05) and firetime
(0xA9) retrieval:

```bash
./build/at128_fetch_correction 192.168.1.201 config/qt128/QT39CF549239CE51_angle.csv angle
./build/at128_fetch_correction 192.168.1.201 config/qt128/QT39CF549239CE51_firetime.csv firetime
```

The shared SDK selects its UDP 3.2 decoder from QT128 packets. The GUI passes
`HESAI_MODEL=QT128` and `HESAI_FIRETIMES=<file>` to the isolated bridge;
existing AT128 callers retain their defaults. QT128 requires both correction
files. Device clocks, spin rate, return mode and destination are not changed.
Only one selected LiDAR is visualized/published by this page, on the existing
`/hesai/points` topic and `hesai_lidar` frame. This is visualization, not a
new clock-synchronization implementation; the ROS header remains arrival time.

The original LiDAR page and standalone calibration workbench now share
`calibration_system/lidar/devices.py` for their device/network/correction
defaults. Registered unit serials were read via PTC inventory (0x07):
AT128 `AT37CB509C33CD54`, QT128 `QT39CF549239CE51`. The standalone workbench
shows these as read-only registration data and reads them again before starting
or recording; a cached value is not an online verification. AT128 management
reads bind their socket to the interface owning the configured host `.88`
address, avoiding ambiguity between the workstation's same-subnet interfaces
without modifying routes. No device settings are written.
