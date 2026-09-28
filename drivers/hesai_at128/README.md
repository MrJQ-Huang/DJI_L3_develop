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

For the current THOR wiring, the AT128 is on `mgbe2_0` while cameras are on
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
`sensor_msgs/msg/PointCloud2`. The GUI receives a bounded JSON preview through
the child process stdout so the Qt process never imports ROS or the vendor
SDK. Device and host addresses are passed explicitly. The default source-port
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
preview is deliberately bounded to keep camera and radar workflows responsive.
