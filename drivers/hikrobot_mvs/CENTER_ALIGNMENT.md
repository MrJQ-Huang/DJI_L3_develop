# AT128 center / camera exposure midpoint trial

## Configuration and method

Tested on 2026-09-29, without GUI acquisition. Read-only PTC configuration
showed AT128 already had Sync Angle enabled at 90 degrees, 200 RPM / 10 Hz.
No LiDAR configuration was written. Both PTP master services remained active.

The six cameras used scheduled Action1, 30 Hz, 5000 us fixed exposure.
Every third exposure midpoint targeted the PTP 100 ms grid. The scheduled
action time was center minus 2500000 ns minus 1340 ns; the latter compensates
the action-to-ExposureStart delay measured in the previous camera test.
Actual ExposureStart event timestamps, not command times, were used for
the final comparison. Camera settings were restored and read back afterward.

AT128 PointCloud2 data was decoded by the existing vendor SDK. In its native
coordinates azimuth is atan2(x, y), so the frontal direction is 90 degrees.
For each laser ring, the nearest valid calibrated ray on either side of
90 degrees (within 0.3 degree) was used to interpolate a crossing time.
No extrapolation was allowed. The fixed reference ring is **64**; this is
an explicitly chosen reference channel, not a claim that all laser channels
cross the optical center together. A second statistic uses the median
crossing time of the visible channels on the same accepted frames.

Error is camera ExposureStart + 2.5 ms minus LiDAR crossing time. Positive
means camera midpoint occurs later. Matching uses device PTP time only,
not host arrival times or PointCloud2.header.stamp.

## Results

An initial run stopped after 978 actions because only four of six ACKs
arrived within the 5 ms ACK window. All six nevertheless delivered 978
frames/events. No automatic retransmission was attempted, to avoid duplicate
exposure. The second run used 20 ms command lead time and 10 ms ACK timeout.

Second run: 1800 scheduled actions over approximately 60 seconds, 1800
frames and 1800 ExposureStart events per camera, no unmatched/duplicate
frames/events or SDK-reported lost packets. Six cameras were Slave at the
end. The LiDAR recorder ran for 85 seconds including margins and received
845 point clouds (844 had at least one usable crossing).

All six cameras gave essentially identical pairing statistics:

| Metric | Fixed ring 64 at 90 degrees | Median visible-channel crossing |
| --- | --- | --- |
| Accepted pairs per camera | 574 | 574 (same frames) |
| Mean signed error | +0.294 ms | -0.980 ms |
| Signed range | -0.0008 to +0.507 ms | -1.278 to -0.369 ms |
| Population standard deviation | 0.174 ms | 0.178 ms |
| P95 absolute error | 0.466 ms | 1.247 ms |
| P99 absolute error | 0.481 ms | 1.261 ms |
| Maximum absolute error | 0.507 ms | 1.278 ms |

23 additional clouds in the camera time window lacked valid bracketing
returns for ring 64 and were excluded, not counted as successful matches.
The counts are not evidence of lossless LiDAR UDP reception. Visible-channel
medians also depend on which surfaces return valid points; they are a
sensitivity check, not a replacement for a fixed physical center reference.

## Limits and next steps

The SDK currently assigns the same packet timestamp to all points in that
packet (`Udp4_3Parser::ComputeXYZI`, `set_timestamp`), without per-channel
firing-time correction. Observed interpolation brackets in the first run
were approximately 40-43 us. Float64 epoch timestamps introduce additional
sub-microsecond rounding. These results are timestamp-based engineering
estimates, not independent optical/hardware-edge measurements.

The fixed reference met a 1 ms goal in this short run; the multi-channel
median did not meet 1 ms worst-case. Do not advertise an all-points or
physical sub-microsecond guarantee. Before compensating the observed bias,
agree on a fixed reference ray or encoder phase definition, account for
per-channel firing timing, and test under longer/full-GUI load.

This is a standalone feasibility test, not a persistent GUI mode. All
camera settings were restored with no readback mismatch. AT128's original
90-degree lock remained unchanged; clock services remain running.

## Reproduction

With the GUI closed, start the recorder in one terminal, then the camera
test in another while the recorder is active:

```bash
docker exec -w /workspace -e PYTHONPATH=/workspace agps bash -lc \
  'source /opt/ros/humble/setup.bash && python3 tools/at128_center_capture.py --duration 85 --output data/timing/at128_center_verified.json'
docker exec -w /workspace -e PYTHONPATH=/workspace agps \
  python3 tools/camera_action_test.py --fps 30 --frames 1800 \
  --lidar-center-grid --output data/timing/camera_lidar_center_verified.json
docker exec -w /workspace agps python3 tools/analyze_center_alignment.py \
  data/timing/camera_lidar_center_verified.json data/timing/at128_center_verified.json \
  --output data/timing/center_alignment_verified.json
```

Use new output names to preserve prior runs. Raw compact crossing data,
camera events, per-pair errors and restoration results remain locally in
`data/timing`; no raw images or full point clouds were saved by these tools.
