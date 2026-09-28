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

On the current THOR installation, six cameras share the switch on `mgbe3_0`.
AT128 and ARS548 share the switch on `mgbe2_0`. ARS548 packets carry VLAN ID
`19`; NetworkManager profile `agps-ars548` creates `ars548.19` on `mgbe2_0`,
assigns `10.13.1.166/24`, and routes `224.0.2.2/32` through that VLAN.
The profile autoconnects and does not install a default route. AT128 continues
using the untagged parent interface and its existing device route.

To reproduce this host configuration (only if the profile does not exist):

```bash
sudo nmcli connection add type vlan con-name agps-ars548 \
  ifname ars548.19 dev mgbe2_0 id 19 \
  ipv4.method manual ipv4.addresses 10.13.1.166/24 \
  ipv4.routes 224.0.2.2/32 ipv4.never-default yes \
  ipv6.method disabled connection.autoconnect yes
sudo nmcli connection up agps-ars548
```

Run these network commands on the host. On THOR, run the driver scripts
inside the `agps` container, where ROS 2 and the workspace are installed.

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

The Nebula sources are based on TIER IV Nebula `v1.1.1`, commit
`f3e3fed26d66c3f4b7f3918c63dca2ccc9810e35`. See `NEBULA_VERSION.lock` for the
exact baseline. Local project changes include ARS548 publication ordering,
fixed-platform BEV tools and corner-reflector calibration support.
