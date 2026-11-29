# Three-sensor reference-time measurement, 2026-09-29

## Method

ARS548 is read directly from multicast 224.0.2.2:42102 on 10.13.1.166.
Only packets from 10.13.1.113 are accepted. Detection method 336 has a
35336-byte UDP payload; device nanoseconds, seconds and sync status follow
the 16-byte SOME/IP and 20-byte E2E headers. Object method 329 is recorded
separately. Packet lengths and timestamp ranges are checked, but the E2E
CRC is not independently validated. No sensor configuration is sent.

This avoids the ROS driver's optional host-timestamp substitution. The
observed radar epoch is consistent with camera/AT128 PTP time (currently
UTC + 37 seconds). Comparisons use device time, never packet arrival time.
Radar list timestamp semantics have NOT been independently established as
the physical measurement midpoint; these are reference-time differences,
not certified simultaneous physical acquisitions.

AT128 remains at its existing enabled 90-degree sync angle. Its reference
is calibrated ring 64's interpolated 90-degree crossing, with the same
packet-level timing limitations documented in
[center alignment](../hikrobot_mvs/CENTER_ALIGNMENT.md).
Camera reference is the ExposureStart event plus half the fixed 5 ms
exposure. Six cameras target the PTP 100 ms grid.

For each valid LiDAR reference within the camera capture interval, select
the nearest radar timestamp and nearest camera midpoint. Reject pairs if
the nearest radar frame is not SYNC_OK; do not skip across an unsynchronized
interval to find a more distant synchronized frame. Endpoints without
bracketing data are excluded. Pair reuse is allowed and unique matches
are reported. A separate radar-to-nearest-camera statistic must not be
confused with the same three-way association.

## Problems found and mitigations

The first 30 Hz camera trial stopped after 315 actions because the SDK
returned no action ACKs within 10 ms; all six cameras nevertheless received
315 frames/events. Settings were restored. This is not a successful
60-second 30 Hz triple-sensor qualification.

The accompanying 90-second radar capture contained 900 detection lists:
719 SYNC_OK and 181 SYNC_LOST (about 18.1 seconds). The host PTP journal
showed TX hardware timestamp polling timeout, followed by MASTER -> FAULTY
and recovery. The dedicated AT128/shared-radar master now explicitly uses
`tx_timestamp_timeout 20` instead of the default 1 ms, in both project and
installed config. Only that ptp4l service was restarted; camera PTP and
PHC discipline were not reconfigured. This is a timeout mitigation, not
proof that the underlying driver issue is eliminated under all loads.

The completed repeat uses 10 Hz cameras, 70 ms command lead and 50 ms ACK
timeout, retaining the same exposure midpoint phase. At 30 Hz the test
still uses 20 ms lead / 10 ms ACK timeout.

## Completed repeat

- Camera window: approximately 60 seconds, 600 commands and 600 frames /
  ExposureStart events per camera; no SDK-reported packet loss, duplicates
  or unmatched frames. All six report Slave at completion. Restoration
  readback had no errors.
- Radar recorder: 100 seconds, 1000 detection lists, all SYNC_OK; no
  malformed captured list packets. The E2E sequence field stayed constant,
  so it cannot establish packet-loss counts.
- Radar device-reference intervals: mean 99.994 ms, range 93.672-106.339 ms,
  population standard deviation 4.433 ms. Nominal 10 Hz is not a perfectly
  fixed 100 ms interval in these timestamps.
- LiDAR recorder: 95 seconds, 934 clouds, 933 with at least one usable
  channel crossing. 585 valid three-way groups, 585 unique radar frames
  per camera, zero groups rejected for radar loss of sync. Not all 600
  cycles yielded usable ring-64/bracketed data; omitted groups are not
  counted as successful matches.

Six cameras have essentially identical results. Values below use cam1;
differences across the cameras are below the displayed precision.

| Comparison | Mean absolute | P95 absolute | Maximum absolute | Signed stddev |
| --- | --- | --- | --- | --- |
| ARS548 minus AT128 center | 48.222 ms | 50.631 ms | 50.728 ms | 2.349 ms |
| ARS548 minus corresponding camera midpoint | 48.513 ms | 50.728 ms | 50.763 ms | 2.304 ms |
| Camera midpoint minus AT128 center | 0.290 ms | 0.460 ms | 0.485 ms | 0.171 ms |

Radar-minus-LiDAR signed range is -50.728 to -43.798 ms. Radar-minus-camera
signed range is -50.763 to -44.249 ms. The three-way time span ranges from
44.249 to 50.763 ms. Thus the observed radar reference is earlier in these
groups; adding it does not preserve sub-millisecond three-way alignment.

Independently matching each radar frame to its nearest 10 Hz camera gives
599 matches, mean absolute 47.877 ms and max absolute 49.499 ms. Its signed
mean is only +1.408 ms due to cancellation between earlier/later frames:
that signed mean must NOT be advertised as alignment accuracy.

## Reproduction and artifacts

With the GUI and other acquisition processes stopped, run radar and LiDAR
recorders in separate terminals, allow LiDAR startup, then run the camera
test while both recorders remain active. Run in the existing container:

```bash
python3 tools/ars548_timing_capture.py --duration 100 --output data/timing/three_sensor_radar_verified.json
# Source ROS Humble and set PYTHONPATH=/workspace for the LiDAR/camera tools.
python3 tools/at128_center_capture.py --duration 95 --output data/timing/three_sensor_lidar_verified.json
python3 tools/camera_action_test.py --fps 10 --frames 600 --lidar-center-grid --output data/timing/three_sensor_camera_verified.json
python3 tools/analyze_three_sensor_timing.py data/timing/three_sensor_camera_verified.json data/timing/three_sensor_lidar_verified.json data/timing/three_sensor_radar_verified.json --output data/timing/three_sensor_verified_summary.json
```

Use new filenames to retain older observations. The JSON report preserves
raw references and every accepted pair. No GUI mode was enabled and no
radar measurement phase was changed. Next steps are validating radar
timestamp semantics and measurement-phase controllability, plus extended
load testing of the PTP timeout mitigation.

## Reversible TimeSlot test (2026-09-29)

Tested runtime TimeSlot changes with `tools/ars548_timeslot_test.py`.
Firmware version bytes were `[5, 72, 20]`; CycleTime remained 100 ms.
Each stage used a 3-second settling period followed by 20 seconds of
measurement. All 1,000 detection-list samples reported SYNC_OK.
Phase below is the device detection timestamp modulo 100 ms, not host
arrival time or a verified physical radar measurement midpoint.

| Stage | TimeSlot | Mean phase | Phase stddev |
| --- | --- | --- | --- |
| Baseline | 10 ms | 51.521 ms | 2.307 ms |
| First change | 20 ms | 51.488 ms | 2.301 ms |
| First restore | 10 ms | 51.472 ms | 2.313 ms |
| Second change | 20 ms | 51.478 ms | 2.305 ms |
| Second restore | 10 ms | 51.505 ms | 2.309 ms |

Both writes were accepted: readback matched the requested configuration
and the configuration counter incremented. However, the observed phase
did not move by approximately 10 ms. This experiment therefore does not
establish TimeSlot as a runtime PTP-referenced measurement-phase control
on this firmware. It does not rule out other operating modes or a restart
requirement; neither was verified and no power cycle was performed.

Only TimeSlot was changed, with the NewRadarParameters flag; other
configuration bytes were preserved. Final restoration and a separate
read-only check confirmed all 52 original configuration bytes, TimeSlot
10 ms, CycleTime 100 ms and SYNC_OK (configuration counter 5).
Camera, LiDAR and PTP settings were not changed by this experiment.
There was no concurrent camera/LiDAR recording, so this is not a new
measurement of three-way alignment error.

Report with original configuration backup and raw timestamps:
`data/timing/ars548_timeslot_trial.json`.
The tool requires exclusive access to the radar data port and restores
the original configuration on normal completion or handled interruption;
power loss or SIGKILL cannot guarantee automatic restoration.

Before further phase tuning, obtain the vendor's definition of TimeSlot,
its activation conditions and the physical meaning of list timestamps.
The existing approximately 2.3 ms reference-phase jitter must also be
accounted for; changing a fixed offset alone cannot establish sub-ms
three-sensor acquisition alignment.

## Reversible 10/20/10 Hz test (2026-09-29)

`tools/ars548_rate_test.py` changed only CycleTime (100 -> 50 -> 100 ms),
leaving TimeSlot at 10 ms. Each stage settled for 3 seconds, captured
LiDAR/PTP for 55 seconds, and triggered 300 exposures per camera at 10 Hz
with 5 ms exposure and the same AT128 center-grid schedule as above.
Radar reception continued throughout each capture. Firmware bytes:
`[5, 72, 20]`. Configuration readback confirmed both cycle changes.

| Stage | Radar device rate | SYNC_OK detections | Camera -> nearest radar mean absolute / max | AT128 center -> nearest radar mean absolute / max |
| --- | --- | --- | --- | --- |
| 100 ms baseline | 9.99997 Hz | 559 / 559 | 48.491 / 50.751 ms | 48.203 / 50.722 ms |
| 50 ms trial | 19.99773 Hz | 1118 / 1118 | 3.684 / 5.843 ms | 3.964 / 6.211 ms |
| 100 ms restored | 9.99994 Hz | 559 / 559 | 48.510 / 50.762 ms | 48.210 / 50.713 ms |

Values use cam1; all six camera results agree at the displayed precision.
Every camera recorded 300 images and 300 exposure events per stage at
approximately 10.000 Hz, zero reported lost packets, no capture/restore
errors, and PTP Slave on the acquisition checks. AT128 diagnostics had
55 fresh samples per stage, all Slave and attached to the expected master.
Maximum absolute device-reported AT128 servo offsets were 2.920, 11.614,
and 0.726 microseconds respectively, not independent clock accuracy.

At 20 Hz, radar timestamp intervals averaged 50.006 ms with range
43.514 to 56.372 ms and standard deviation 4.458 ms. Host reception rate
was approximately 19.995 Hz. Thus the rate increase was measured in data,
not merely accepted in configuration; individual intervals remain uneven.

For the 20 Hz trial:
- Camera -> nearest radar: 300 pairs, signed range +1.693 to +5.843 ms,
  standard deviation 1.273 ms, P95 absolute 5.679 ms.
- AT128 fixed ring-64 center -> nearest radar: 294 valid three-way groups,
  signed range +1.719 to +6.211 ms, standard deviation 1.401 ms.
- Camera midpoint minus AT128 reference: mean absolute 0.290 ms,
  maximum absolute 0.485 ms.
- Three-way timestamp span: mean 3.964 ms, P95 6.065 ms, maximum 6.211 ms.
- Reverse matching every radar frame to the nearest 10 Hz camera gives
  598 matches with mean absolute 26.546 ms and maximum 49.631 ms. The
  additional radar frames cannot all share the low-error 10 Hz groups.

Valid three-way group counts were 294, 294 and 298 across the stages;
missing/unsuitable center crossings are not successful matches. The LiDAR
recorder received 540 and 537 clouds in the first two stages (approximately
9.892 and 9.814 Hz by host callback timestamps); these reception figures
are not proof that the physical scan rate changed.

Conclusion: this short trial demonstrates substantially improved 10 Hz
timestamp-based association when the radar runs at 20 Hz, not universal
6.211 ms accuracy or simultaneous physical sampling. The radar list
timestamp's physical reference remains unverified. Repeatability after
restarts, long-duration drift and dynamic-scene accuracy remain untested.
Nearest matching also requires buffering future radar frames; timestamps
alone do not measure end-to-end application latency.

All original 52 configuration bytes were restored and independently read
back: CycleTime 100 ms, TimeSlot 10 ms, SYNC_OK, configuration counter 8.
No permanent 20 Hz setting or GUI change was applied. Raw data, camera
restoration records, PTP samples and all pairings are under
`data/timing/ars548_rate_trial_20260929/` (`report.json`, stages `0/1/2`).

Reproduction (exclusive sensor access, existing PTP services active):

```bash
source /opt/ros/humble/setup.bash
PYTHONPATH=/workspace python3 tools/ars548_rate_test.py --output-dir data/timing/NEW_rate_trial
```

Use a new directory. The tool backs up configuration before writes and
attempts restoration on handled failures; power loss or SIGKILL cannot
guarantee automatic restoration.
