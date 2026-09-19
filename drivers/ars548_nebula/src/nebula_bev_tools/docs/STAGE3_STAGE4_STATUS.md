# Nebula Radar-BEV Stage 3/4 Status

## Coordinate Policy

- `target_frame` is empty by default, so all BEV products remain in the
  incoming `continental` radar frame.
- Setting `target_frame: base_link` activates tf2 lookup and transforms
  position, orientation, velocity, and acceleration records.
- A frame is skipped when the measured transform is unavailable.
- The upstream example `object_frame: base_link` is not accepted as proof of a
  calibrated extrinsic. Current thesis launch files override it to
  `continental`.
- A provisional fixed-platform profile is available in
  `fixed_platform_initial_extrinsics.yaml`. It defines
  `ground_base -> radar_front -> continental` with an estimated height of
  0.545 m and zero RPY. It is explicitly not a vehicle calibration.

## Stage 3 Outputs

| Topic | Layers / type |
| --- | --- |
| `/radar/nebula/bev_grid` | Object footprint `OccupancyGrid` |
| `/radar/nebula/bev_markers` | box, ID, velocity arrow `MarkerArray` |
| `/radar/nebula/multi_channel_bev` | occupancy, velocity x/y, RCS, confidence, count |
| `/radar/nebula/persistence_bev` | six channels plus persistence |
| `/radar/nebula/rsta_bev` | gated/decayed/velocity-warped RSTA plus persistence |
| `/radar/nebula/rsta_bev_visual` | NaN-masked RViz heatmap |

The same first 90 single-frame outputs replayed twice produced the identical
ordered-layer SHA256 digest:

`32b58b5e047151ee1a801d56324482b392adb44696843306c6f933169283a686`

## Stage 4 Dataset Contract

- `recording_profile.yaml` defines radar, vehicle, TF, and future camera topics.
- `bag_audit` reports completeness, rates, timestamp continuity, estimated
  dropped frames, per-frame counts, field distributions, and Object ID life.
- `bev_exporter_node` writes compressed float32 chunks with channel units,
  geometry, timestamps, config snapshots, and one scene-level split.
- `frames.jsonl` is the single-frame sample index.
- `sequences.jsonl` is the continuous fixed-length temporal sample index.
- `dataset_manifest` rejects conflicting splits for the same continuous scene.

## Current Data Limitation

`ars548_nebula_stage1_002` is a complete radar-interface recording but not a
complete vehicle or multimodal dataset. It has no TF, odometry, IMU, steering,
camera, or valid tracked objects. It validates software and file contracts
only, not detection accuracy, tracking quality, or RSTA improvement.

## Real Fixed-Platform Exports

`fixed_realworld_mixed_000` through `005` were exported through raw packet
decoding with the provisional static TF enabled. All resulting RSTA-BEV scenes
are explicitly in `ground_base` and together contain 18,598 frames at
approximately 20 Hz, 189 compressed chunks, seven channels with shape
`[frame, 7, 160, 120]`, and 18,574 five-frame sequence windows. The exports
occupy approximately 175 MB. The raw-bag file-list/size/mtime digest remained
unchanged before and after export.

Packet re-decoding produced 2 to 10 fewer complete detection frames per scene
than the already-decoded DetectionList count stored in each bag. This is
consistent with partial packet groups at bag boundaries or startup queue
effects and is below 0.35% for these scenes. It must be eliminated or recorded
as an explicit conversion policy before formal training. The exports are
suitable for pipeline and temporal-method development, but remain unassigned
and have no independent class or 3D-box ground truth.
