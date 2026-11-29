# Hikrobot MVS integration

Six-camera clock synchronization on THOR: see [PTP.md](PTP.md) for the
verified PTP profile, host services, camera enable/check command and limits.

## GUI acquisition defaults

When an MV-CS023-series camera is opened by the GUI (including the primary,
secondary, overview worker and FAST-Calib paths), automatic gain is disabled
and gain 12 is requested and checked before acquisition. The connected
CS023 units quantize this to approximately 11.9906; controls show the actual
readback. Operators can still adjust gain after connection. Other camera
models keep their gain settings; no camera user set is written.

The overview retains the six serial-bound CAM positions and adds a separate
three-position unbound preview row. Newly enumerated unbound cameras start
preview automatically at up to 10 fps using the existing MVS backend.
The row provides a manual device refresh button; there is no periodic
background discovery. Extra devices are reported
without replacing the six bound positions. Disconnecting an unbound preview
pauses its automatic restart until manually connected or enabled through
the global sensor action. Three unbound previews have a separate connection
capacity from the six bound cameras. This does not bind a camera, assign
intrinsics or enable synchronized triggering for the new device.

This directory is the stable project location for the proprietary Hikrobot MVS
SDK used by the two GigE cameras. The SDK payload is not committed because the
current installation is about 529 MB and is governed by Hikrobot's license.

The application resolves MVS in this order:

1. the `MVS_ROOT` environment variable;
2. `drivers/hikrobot_mvs/MVS` inside this repository;
3. the system installation `/opt/MVS`;
4. the legacy path `$HOME/.local/opt/MVS-5.0.1`.

## Recommended team setup

Install the official Linux MVS SDK first. If it is installed at `/opt/MVS`, run:

```bash
./drivers/hikrobot_mvs/scripts/link_system_install.sh /opt/MVS
./drivers/hikrobot_mvs/scripts/check_sdk.sh
```

The first command creates the ignored local link
`drivers/hikrobot_mvs/MVS -> /opt/MVS`. It does not copy or modify the official
installation.

Alternatively, place an authorized complete SDK directory directly at:

```text
drivers/hikrobot_mvs/MVS/
```

It must contain at least:

For x86_64 SDKs:

```text
MVS/lib/64/libMvCameraControl.so
MVS/Samples/64/Python/MvImport/MvCameraControl_class.py
```

For ARM64/aarch64 SDKs:

```text
MVS/lib/aarch64/libMvCameraControl.so
MVS/Samples/aarch64/Python/MvImport/MvCameraControl_class.py
```

Both layouts must also contain:

```text
MVS/bin/MVS
MVS/bin/Ip_Configurator
```

Then verify the connected cameras from the project root:

```bash
./drivers/hikrobot_mvs/scripts/check_sdk.sh
./run.sh probe
```

Expected serial/IP mapping:

- `DB2189859 -> 192.168.1.213/24`
- `DB2189878 -> 192.168.1.214/24`
- host camera address `192.168.1.88/24`

Only live acquisition requires MVS. Offline intrinsic/extrinsic computation from
existing images does not require the SDK.
