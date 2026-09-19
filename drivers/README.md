# Sensor drivers

All hardware integrations are organized under this directory.

| Sensor | Directory | Distribution |
| --- | --- | --- |
| Hikrobot GigE cameras | `hikrobot_mvs/` | integration scripts tracked; proprietary MVS SDK placed/linked locally |
| Continental ARS548 | `ars548_nebula/` | required Nebula source and project tools tracked in this repository |
| LiDAR | reserved for a later driver module | not implemented yet |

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

Local/generated content is intentionally excluded from Git:

- `hikrobot_mvs/MVS`: proprietary SDK payload or local symbolic link;
- `ars548_nebula/{build,install,log}`: ROS 2 build products;
- raw images, radar bags and other large sensor captures.

The repository therefore remains reasonably small while preserving source,
configuration, scripts and exact directory conventions needed by the team.
