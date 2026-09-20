# Sensor drivers

All hardware integrations are organized under this directory.

| Sensor | Directory | Distribution |
| --- | --- | --- |
| Hikrobot GigE cameras | `hikrobot_mvs/` | integration scripts tracked; proprietary MVS SDK placed/linked locally |
| Continental ARS548 | `ars548_nebula/` | required Nebula source and project tools tracked in this repository |
| Hesai AT128 LiDAR | `hesai_at128/` | local SDK link plus isolated C++/ROS 2 bridge |

Official upstreams:

- Hikrobot MVS Linux download: <https://www.hikrobotics.com/cn/machinevision/service/download?module=0>
- Hesai SDK 2.0: <https://github.com/HesaiTechnology/HesaiLidar_SDK_2.0>
- TIER IV Nebula: <https://github.com/tier4/nebula>

The project carries its ARS548 Nebula source changes in `ars548_nebula/src`.
Use the official Nebula repository for provenance and upstream updates, but do
not replace this directory with a fresh checkout because that would discard
the tested project-specific fixes.

## New workstation checklist

From the repository root:

```bash
# 1. Install the official Hikrobot Linux MVS SDK, then expose it to the project.
./drivers/hikrobot_mvs/scripts/link_system_install.sh /opt/MVS
./drivers/hikrobot_mvs/scripts/check_sdk.sh

# 2. Install and build the repository-provided ARS548 ROS 2 workspace.
./drivers/ars548_nebula/scripts/install_dependencies.sh
./drivers/ars548_nebula/scripts/build.sh

# 3. Verify hardware networks.
./run.sh probe
./drivers/ars548_nebula/scripts/check_network.sh

# 4. Start radar processing, then start the GUI in another terminal.
./drivers/ars548_nebula/scripts/start_calibration.sh
./run.sh gui
```

## Hesai AT128

The AT128 integration uses the vendor SDK as the decoder and wraps it in a
separate process. The Qt GUI starts and stops that process from the LiDAR page;
the camera and ARS548 processes do not share its socket, SDK objects or Qt
worker state.

The SDK is intentionally kept outside Git. Link the local installation and
build the bridge:

```bash
git clone --branch v2.0.12 --recurse-submodules \
  https://github.com/HesaiTechnology/HesaiLidar_SDK_2.0.git \
  "$HOME/Downloads/HesaiLidar_SDK_2.0"
ln -sfn "$HOME/Downloads/HesaiLidar_SDK_2.0" drivers/hesai_at128/SDK
./drivers/hesai_at128/scripts/build.sh
```

The current AT128P setup uses device `192.168.1.202`, host `192.168.1.88`,
PTC port `9347`, UDP destination port `2369`, and UDP source port `10000`.
The correction file is selected in the GUI and defaults to the AT128P file
shipped with the local SDK. The bridge publishes complete point clouds on
`/hesai/points`, including ring, confidence, and per-point timestamp fields;
the GUI receives only a bounded preview stream.

Local/generated content is intentionally excluded from Git:

- `hikrobot_mvs/MVS`: proprietary SDK payload or local symbolic link;
- `hesai_at128/SDK`: local Hesai SDK payload or symbolic link;
- `hesai_at128/{build,log}`: local bridge build products and runtime logs;
- `ars548_nebula/{build,install,log}`: ROS 2 build products;
- raw images, radar bags and other large sensor captures.

The repository therefore remains reasonably small while preserving source,
configuration, scripts and exact directory conventions needed by the team.
