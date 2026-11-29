# Six-camera PTP on THOR

This configuration synchronizes camera clocks only. It does not synchronize
exposure triggers or enable radar PTP. Existing frame rates and trigger modes
are not changed by the setup tool.

## Verified hardware and protocol

- Six MV-CS023-10GC cameras, firmware V4.0.18 251120 1699541.
- Camera switch uplink: `mgbe3_0`, host address `192.168.1.88`.
- PTPv2, UDP/IPv4, domain 0, E2E (Delay_Req / Delay_Resp observed).
- THOR master clock identity: `742554.fffe.282121` on this installation.
- `GevIEEE1588Status=8` is Slave in the cameras' own GenICam XML.
- Enabled PTP changes their timestamp tick frequency to 1 GHz.
- Firmware exposes neither `GevIEEE1588SlaveOnly` nor
  `GevIEEE1588OffsetFromMaster`; do not invent readings for these nodes.
- Camera Delay_Req uses transportSpecific=8. The master needs
  `ignore_transport_specific 1` to respond. A Slave status alone was not
  sufficient to establish that delay measurements were working.

## Host setup

Run on the THOR host, not in Docker:

```bash
sudo apt-get install linuxptp
sudo bash drivers/hikrobot_mvs/scripts/install_camera_ptp.sh
```

`agps-camera-ptp` serves the camera network using hardware timestamps.
`agps-camera-phc` disciplines that interface's PHC from `CLOCK_REALTIME`;
the existing system NTP service remains the system-clock owner. The PHC is
resolved by interface name, not a hard-coded `/dev/ptpN` number. `phc2sys -w`
gets the PTP/UTC offset from ptp4l. This is a local NTP-referenced master,
not a GNSS-disciplined or certified traceable source.

The two host services autostart. Check them with:

```bash
systemctl status agps-camera-ptp agps-camera-phc
sudo pmc -u -s /run/agps-camera-ptp -b 0 'GET TIME_PROPERTIES_DATA_SET' 'GET PORT_STATS_NP'
sudo journalctl -u agps-camera-phc -n 20
```

## Enable and check cameras

Release all six cameras in the GUI first. Check `currentUtcOffset` with the
above pmc command. It was 37 seconds in the verified deployment; substitute
the actual master value in the command below.

```bash
docker exec -w /workspace -e PYTHONPATH=/workspace agps \
  /usr/bin/python3 tools/camera_ptp.py --enable --duration 60 \
  --utc-offset 37 --output data/timing/camera_ptp_check.json
```

Omit `--enable` for a check that does not change the PTP enable setting.
The tool verifies all six serial numbers, waits for Slave, then records
one timestamp latch sample per camera per second. It closes every camera
handle on completion, allowing the GUI to reconnect. Do not run it while
the GUI or another program owns the cameras exclusively.

Camera PTP is enabled at runtime. No UserSetSave is issued, to avoid
overwriting exposure, gain or other saved settings. Camera power-cycle
persistence has NOT been tested: rerun the enable command after power
cycling cameras, before opening them in the GUI. No automatic camera
reconfiguration service has been installed.

## Deployment verification (2026-09-29)

- After the transportSpecific fix, all six cameras remained Slave for
  60 samples each over a 60-second check.
- Master port counters confirmed E2E Delay_Req reception and Delay_Resp
  transmission (250 each at the verification snapshot).
- A 15-second concurrent acquisition test at a requested 30 fps received
  449 frames per camera, approximately 29.92 fps including acquisition
  overhead. No SDK-reported lost packets or frame-read errors occurred;
  every sampled PTP status remained Slave.
- Test handles were closed and the previous frame-rate and packet-pacing
  settings restored. Host timing services remain enabled and running.
- Local results: `data/timing/camera_ptp_verified_20260929.json` and
  `data/timing/camera_ptp_load_20260929.json`. These are deployment artifacts,
  not portable calibration data. Long-term and power-cycle tests remain.

These checks establish working clock synchronization, not a certified
camera-to-camera offset bound or simultaneous exposure.

## Scheduled exposure feasibility test (2026-09-29)

For the subsequent AT128 center / camera exposure midpoint trial, see
[center alignment measurements](CENTER_ALIGNMENT.md). The current test
script uses a 20 ms command lead and 10 ms ACK timeout following that trial.

The six cameras subsequently passed a separate scheduled-action test.
All expose `ScheduledActionCommand_Inq=1`, `ActionQueueSize=1`, trigger
source Action1, and ExposureStart events. The supported trigger selector
is FrameBurstStart; a burst count of one yields one frame per action.

The standalone test temporarily uses continuous acquisition, Action1
triggering, fixed 5000 us exposure, zero trigger delay, disabled frame-rate
limiting and GevSCPD=400. It assigns a test-specific action device/group key,
targets only the camera subnet/interface, and sends each command 15 ms
before its PTP execution time. Each command must return six successful
ACKs. The one-entry queue forbids filling a long future schedule.

Results:

| Test | Commands | Frames per camera | ExposureStart events per camera | Reported packet loss |
| --- | --- | --- | --- | --- |
| 10 Hz preliminary | 30 | 30 | 30 | 0 |
| 30 Hz, approximately 30 seconds | 900 | 900 | 900 | 0 |

The 30 Hz run had no unmatched/duplicate frames or exposure events, no
frame-number gaps, and all six cameras were Slave at completion. Same-action
ExposureStart timestamp spread across the six cameras: mean 27.53 ns,
range 7 to 40 ns, population standard deviation 7.01 ns. Frame timestamp
spread: mean 15.36 ns, maximum 38 ns. ExposureStart timestamps were about
1.32 to 1.36 us after the commanded execution time.

These are device-reported timestamps in the cameras' synchronized local
clocks, NOT an independent measurement of physical exposure skew. Residual
PTP clock error and sensor timing can remain hidden. Verify physical timing
using exposure output signals/oscilloscope or a common optical timing target
before specifying a physical accuracy guarantee. The test drains native
SDK image buffers without GUI rendering or color conversion; it is not a
full application-load or long-duration qualification.

To repeat with the GUI closed (inside the existing container):

```bash
docker exec -w /workspace -e PYTHONPATH=/workspace agps \
  python3 tools/camera_action_test.py --fps 30 --frames 900 \
  --output data/timing/camera_action_repeat.json
```

The test journals modified settings, stops acquisition, restores them in
reverse order and checks readback before releasing all handles. No user
sets are saved. It leaves the normal GUI acquisition mode unchanged.
The original device settings and raw observations are in
`data/timing/camera_action_30hz_20260929.json`; the separate reopen and
free-running capture check is in `camera_action_restored_20260929.json`.
All six passed restoration checks and could receive free-running images.
Integration into the GUI requires a persistent scheduler, acquisition
ownership, sync-loss handling and frame grouping; it is not enabled by
this feasibility test.

## Interpreting timestamps

Camera timestamps use the PTP time domain; do not compare them directly
with Unix nanoseconds without accounting for the master time properties.
Read the actual tick frequency instead of assuming the pre-PTP value.
The existing image metadata retains the raw device timestamp and has not
been converted to UTC by this change.

The checker brackets each GVCP timestamp-latch command with host times.
Its bounds and midpoint estimates include command latency and host clock
uncertainty. They are not camera servo-offset telemetry and cannot certify
microsecond exposure alignment. PHC servo RMS values describe only the
host-to-PHC link, not camera-to-master precision. Also verify PTP packet
exchange, long-term stability, loaded operation and power-cycle behavior.

To stop host timing services:

```bash
sudo systemctl disable --now agps-camera-phc agps-camera-ptp
```

This does not reset camera settings. With no master present, PTP-enabled
cameras may elect a camera master. Disable `GevIEEE1588` through MVS if
returning to independent clocks; before this deployment cam4 was enabled
and the other five cameras were disabled.
