# ARS548 Nebula ROS 2 workspace

This directory is the reproducible ARS548 driver workspace used by the joint
calibration application. It contains the minimum Nebula source required for a
Continental ARS548, plus this project's `nebula_bev_tools` package.

## Included components

- `src/nebula_core`: shared Nebula messages, decoder and ROS infrastructure.
- `src/nebula_continental`: Continental ARS548 driver and messages.
- `src/nebula`: Nebula metapackage and launch support.
- `src/nebula_bev_tools`: BEV export, visualization and corner-reflector tools.
- `NEBULA_VERSION.lock`: upstream revision and local patch record.
- `NEBULA_LICENSE`: upstream Apache-2.0 license.

Generated `build/`, `install/` and `log/` directories are intentionally not
tracked. Raw radar bags also remain outside Git.

## Platform assumptions

- Ubuntu 22.04
- ROS 2 Humble installed at `/opt/ros/humble`
- ARS548 at `10.13.1.113`
- host radar interface/VLAN at `10.13.1.166/24`
- radar UDP data port `42102`

The network values are stored in
`src/nebula_continental/nebula_continental/config/ARS548.param.yaml`.

On the current THOR installation (verified 2026-10-21), ARS548 and QT128 share
the switch uplink on `mgbe0_0`. ARS548 packets carry VLAN ID
`19`; NetworkManager profile `agps-ars548` creates `ars548.19` on `mgbe0_0`,
assigns `10.13.1.166/24`, and routes `224.0.2.2/32` through that VLAN.
The profile autoconnects and does not install a default route. QT128 continues
using the untagged parent (`192.168.1.90/24`) and its existing `.201/32` route.
The switch must pass VLAN 19 tagged traffic to the host. Camera and AT128
profiles are independent and were not changed by this migration. A 12-second
ROS subscription received 120 `/detection_points` frames (about 10.01 Hz),
with 73-98 valid points per frame, and the existing GUI displayed live radar
points without restarting the camera or LiDAR acquisition processes.

To reproduce this host configuration (only if the profile does not exist):

```bash
sudo nmcli connection add type vlan con-name agps-ars548 \
  ifname ars548.19 dev mgbe0_0 id 19 \
  ipv4.method manual ipv4.addresses 10.13.1.166/24 \
  ipv4.routes 224.0.2.2/32 ipv4.never-default yes \
  ipv6.method disabled connection.autoconnect yes
sudo nmcli connection up agps-ars548
```

Run these network commands on the host. In the current perception system,
run the driver scripts inside `agps-perception-ui`, where this repository is
mounted at `/workspace`. The older `agps` container has a separate workspace;
its build does not prepare the current application's drivers.

## First-time setup

Run from the project root:

```bash
./drivers/ars548_nebula/scripts/install_dependencies.sh
./drivers/ars548_nebula/scripts/build.sh
```

`install_dependencies.sh` uses `rosdep` and therefore asks for `sudo` when apt
packages are missing. Run it once per development machine. Run `build.sh` again
after changing ROS packages. The build script deliberately uses CMake `Release`,
matching the validated Nebula workspace and its upstream runtime assertions.

The GUI container also needs `ros-humble-autoware-cmake`,
`ros-humble-autoware-sensing-msgs`, `ros-humble-radar-msgs`,
`ros-humble-sync-tooling-msgs` and `nlohmann-json3-dev`. These are ROS/build
dependencies, separate from the YOLO and BEV environments. A source checkout
alone is insufficient: build this workspace in the actual GUI container.

## Start and verify

Connect the radar, then run:

```bash
./drivers/ars548_nebula/scripts/check_network.sh
./drivers/ars548_nebula/scripts/start_calibration.sh
```

`start_calibration.sh` runs the ARS548 hardware driver and corner-reflector
detector together. Keep that terminal open. In a second terminal start the GUI:

```bash
./run.sh gui
```

The GUI now uses this workspace by default. Open the millimeter-wave radar page
to inspect and record the tracked reflector.

Network preflight passively checks for packets from `10.13.1.113:42402` on
`224.0.2.2:42102` through the selected host address. It does not use raw ICMP
or require extra GUI capabilities. No packets within three seconds is a
startup failure, distinct from missing build artifacts. Startup failures are
shown on the radar page with the retry button restored. ROS subprocess logs
default to this workspace's `log/ros-<uid>` rather than an inaccessible
container home directory; an explicit `ROS_LOG_DIR` remains respected.

The default corner-reflector search is indoor, range 0.2-80 m, elevation -12 to
+12 degrees, no range hint, RCS >= 0 dBsm and PPV >= 50%, with validity checks.
The GUI offers indoor/outdoor modes in the corner-filter tab. Indoor uses XY
neighborhoods and robust Huber line fits to suppress extended wall-like support,
then favors foreground strong returns over same-bearing rear clutter. Outdoor
skips this suppression and ranks qualifying reflections by RCS and PPV.
Both modes highlight all surviving candidates in red and label only the primary.
The return count is not a count of physical corner reflectors.
The candidate SPHERE_LIST marker carries mode, suppression counts and track ID
as JSON in its non-rendered text field; legacy primary markers remain available.
Switching the primary track clears GUI calibration samples.

For a single reflector known to be straight ahead, set the existing azimuth
limits to -10/+10 degrees, then apply and reacquire. These are hard acquisition
limits, not a fixed target distance. This local overlay is saved independently
of the broad defaults and can be widened for later off-axis calibration.
Once acquired, a spatially associated target keeps its identity even if a
brighter return appears elsewhere; a new target requires sufficient missed
frames and multi-frame confirmation, or an explicit reacquire operation.
The old acquisition RCS/PPV margin parameters remain accepted for configuration
compatibility, but do not authorize a gate-external return to steal a live lock.

This is heuristic suppression, not semantic wall/reflector recognition. Sparse
walls and same-bearing multiple reflectors can still be confused. Static points
are retained because the calibration target can also be stationary. Manually
configured ROI limits remain hard filters; the old saved 2.5-4.5 m ROI must be
widened explicitly for moving targets. Raw PointCloud2 rendering is not cropped.
See `docs/gui_workbench.md` in the project root for thresholds and limitations.

After a successful GUI apply/readback/reacquire operation, the confirmed filters
are atomically saved to `config/corner_reflector.local.yaml` in this workspace.
The launcher loads that local overlay after the base configuration on every
start. It persists across host/container restarts via the workspace mount and
is ignored by Git. Reads and unconfirmed edits do not overwrite it; failed saves
are reported and leave the previous file intact. To restore the base preset,
stop the radar, rename the local overlay as a backup, then restart.

Useful diagnostics in another sourced terminal:

```bash
source /opt/ros/humble/setup.bash
source drivers/ars548_nebula/install/setup.bash
ros2 topic hz /continental_detections
ros2 topic echo /radar/calibration/corner_reflector --once
```

Stop the launch with `Ctrl+C`. Do not run another Nebula hardware process at the
same time because both processes would compete for the same UDP stream.

## Provenance

For the device-time comparison against AT128 center crossings and camera
exposure midpoints, see [three-sensor timing measurements](TIMING.md).

The Nebula sources are based on TIER IV Nebula `v1.1.1`, commit
`f3e3fed26d66c3f4b7f3918c63dca2ccc9810e35`. See `NEBULA_VERSION.lock` for the
exact baseline. Local project changes include ARS548 publication ordering,
fixed-platform BEV tools and corner-reflector calibration support.
