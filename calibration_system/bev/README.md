BEV service contract, version 1
===============================

Run `python scripts/bev/worker.py` in the independent BEV runtime. No model or
GPU dependency is imported by `calibration_system.bev` or the GUI. The worker
loads the selected mode once while it remains enabled, retaining one model.
Switching L/CL releases the previous model before loading the next; disabling
releases model tensors and the unused CUDA allocator cache once. An idle service
initializes as disabled and maintains heartbeats without loading a model. The
CUDA context may remain until process exit. The worker polls
every 100 ms, holds no input lock during inference, has no inference queue, and
stops on SIGINT/SIGTERM. Loading/inference are synchronous native-library calls;
signal handling requests shutdown, which completes when that call returns.
No SDK, ROS, driver or device lifecycle belongs to this service.

Initial live deployment defaults to **L · 试运行**, with the original **1.0 s**
freshness cap in the service and bridge and **0.1 s** camera/cloud pairing gate.
Explicit CL selections remain available for offline replay and diagnostics.
Five recorded real-input CL samples completed successfully; the four warm
samples had a median service wall time of **889.6 ms**, excluding capture/UI.
This is not a real-time acceptance result or an FPS claim. L returned three
distinct live results within the unchanged cap (observed request ages
0.52–0.69 s). Evidence: `data/bev/verification/recorded-stage-timings/findings.json`
and `data/bev/verification/live-L-original-1s/summary.json`.

The BEV panel uses the existing Qt/QPainter GUI. Application GL/OpenGL
initialization remains separate from CUDA model inference in this worker.

CLI: `--config FILE`, `--runtime-dir DIR`, `--exchange DIR`, `--clouds DIR`,
`--bundle-dir DIR`, `--calibration-session PATH` (alias `--session`),
`--geometry-profile PATH`, `--device cuda:0`, `--path-map HOST=CONTAINER`,
`--once`. Default paths from the repository:

* BEV control/results: `data/bev/runtime/`
* Independent cam1 `LatestFrameExchange`: `data/bev/runtime/frames/`
* Existing complete cloud history: `data/perception/runtime/clouds/`
* Executable bundle: `data/bev/workspaces/20261105/bev_vehicle_bundle/`
* Original bundle, owned by deployment: `data/bev/bundles/20261105/bev_vehicle_bundle/`

`--exchange` may explicitly point to `data/perception/runtime` for an existing
camera producer. BEV's default exchange continues independently when YOLO is off.
Cloud history must already have a producer; this worker never starts one.
The host launcher owns the idle service/container (`.up`/`.down`). GUI
`.start`/`.stop` operations own only control/health; the worker needs no Docker
access. Disabled heartbeats remain available after GUI detection is stopped.

Control belongs to the GUI/supervisor; write it atomically:

```json
{"version":1,"enabled":true,"mode":"L","source":"live","revision":1}
```

Mode is `L` or `CL`. Source defaults to `live`. To display a golden sample:

```json
{"version":1,"enabled":true,"mode":"CL","source":"replay","fixture_id":"00000"}
```

Golden IDs: `00000`, `00200`, `04673`, `05073`, `08385`. Golden replay reads the
server reference JSON, verifies its bundle-manifest digest, and needs no GPU.
It is **not local inference**. Results have `state:"replay"`, `source:"replay"`,
`provenance.kind:"golden_reference"`, `inference_executed:false`, and
`model_ref:"vod_training_reference"`. Capture timestamp/age and cam1 projection
are null. Do not overlay dataset fixtures onto the live camera. If the working
directory is not yet extracted, read-only golden replay can read the original
ZIP at `/home/agpc/Desktop/BEV_L_CL_部署包_20261105.zip`. No extraction is performed.

To execute the actual resident model on those raw fixture inputs:

```json
{"version":1,"enabled":true,"mode":"CL","source":"replay","replay_kind":"fixture_inference","fixture_id":"00000"}
```

This requires the extracted executable bundle and the isolated GPU runtime.
The worker verifies fixture file hashes and input budgets, invokes the bundle's
`load_frame` and model prediction, and publishes `state:"replay"`,
`reason:"fixture_inference_complete"`, `provenance.kind:"fixture_inference"`,
`inference_executed:true`. Results are cached for an unchanged fixture/mode
while enabled. Disabling frees the model and cache; re-enabling executes again.
It needs the fixture's dataset calibration, not a fabricated vehicle model_ref
profile. Timestamp/age, live request and projected_cam1 remain null. Missing GPU
dependencies produce model_unavailable with empty boxes; there is no fallback
to reference results. `replay_kind` defaults to `golden` for existing controls.

Each publication atomically replaces `result.json`, then `status.json`. Read
status/result/status and accept only matching `publication_id` across all three.
A single flock prevents duplicate workers. Readers must also age
`published_monotonic` on this host; process death cannot clear a file.

Both outputs carry `version:1`, publication ID, sequence, state, error, reason,
enabled, mode, source, model_id, model_ref, frame_id, published_monotonic,
published_unix, capture_timestamp, capture_clock_domain, capture_age_s, control,
request, cloud and provenance. `error` is null for ordinary unavailability.
States: `disabled`, `needs_geometry`, `needs_input`, `waiting_input`, `loading`,
`model_unavailable`, `ready`, `replay`, `error`, `stopped`. Unavailable/stopped
results always clear detections. `status.json` adds models_loaded, worker_pid
and detection_count; it omits the box/score/label arrays and projected_cam1.

Result payload:

* `boxes`: at most 50 arrays `[x,y,z_bottom,dx,dy,dz,yaw]`, metres/radians,
  bottom face center, x forward/y left/z up, positive yaw toward +y.
* `scores`, `labels`: parallel arrays; `classes` is exactly
  `["Pedestrian","Cyclist","Car"]` (IDs 0,1,2).
* `box_format:"x,y,z_bottom,dx,dy,dz,yaw"`,
  `coordinate_frame:"model_reference"`, `units:"meters,radians"`,
  `axes:"x_forward_y_left_z_up"`.
* `request`: the entire original camera request. Sensor inference also echoes
  all `LatestFrameExchange.IDENTITY_FIELDS` at the result's top level, with no
  replacement of serial/generation/frame/time. Overlay only the matching
  retained source image, not a newer camera frame.
* `cloud`: original cloud metadata, its history generation/sequence/boot ID and
  payload SHA256. Cloud frame_id is its coordinate frame, not camera frame_id.
* `input_age_s`: live age of the older camera/cloud host receipt. Camera
  captured_at is preserved as capture_timestamp. Its clock mapping is not
  established by the transport, so capture_clock_domain/capture_age_s are null
  with an explicit provenance reason. Never manufacture a hardware timestamp.
* `request_age_s` and `cloud_age_s`: individual host-receipt ages, including on
  failed post-validation; all receipt ages remain null for recorded replay.
* `timings_ms`: service wall time for get_geometry, load_input, prepare,
  backend_init, predict, post_validation and total; unreached stages are null.
  Timings also appear in status/error provenance, with timing_failed_stage and
  cached-prediction/backend-initialization context. Prediction includes backend
  synchronization; final publication, capture and GUI time are excluded.
* `projected_cam1`: null unless authorized; otherwise camera identity, raw image
  dimensions/orientation, geometry provenance and `boxes` entries
  `{box_index,corners_uv}`. Corner order: z bottom then top, within each layer
  y=-half/+half, within each row x=-half/+half, rotated by yaw. Boxes crossing
  the camera plane are omitted. Projection uses current raw-image distortion.
  This is an overlay proposal, not another 2D detector.

Do not interpret missing geometry, empty arrays, or reference replay as a live
scene with no objects. No tracks, speeds or calibrated uncertainty are claimed.

Configuration and geometry
--------------------------

Config is a strict JSON object with `version:1` and any `BevConfig` fields;
unknown fields fail. Explicit paths resolve relative to the config file.
Container paths can be mapped explicitly, without rewriting calibration files:

```json
{"version":1,"calibration_session":"/home/agpc/Desktop/agps-perception-v1/data/calibration/session/session.json","path_mappings":{"/home/agpc/Desktop/agps-perception-v1":"/workspace"}}
```

Use the actually selected session path, not the illustrative session directory
above. All configured filesystem fields use the longest matching whole path
prefix. The CLI equivalent is
`--path-map /home/agpc/Desktop/agps-perception-v1=/workspace`; it also maps an
explicit `--config` path before reading it. `--session /workspace/...` can
directly override the selected calibration path. There is no filename-based
session lookup, implicit host path guessing, or calibration file mutation.
Select calibration_session and geometry_profile explicitly. Default paths
contain **no measured geometry**; enabled live therefore reports
`needs_geometry: measured_model_ref_profile_missing` before model loading.

There is no safe default model alignment inferable from just an up vector or
ground plane: those do not establish forward heading, model origin, training
ground height, camera equivalence or intensity distribution. Never insert an
identity transform as a placeholder.

A measured profile must contain all these fields (actual measurements required;
no synthetic production profile is distributed):

* version 1, model_id `frozen_six_mode`, a nonempty model_ref,
  axes `x_forward_y_left_z_up`, units `m`, measurement_method `surveyed`,
  `target_fit`, or `ground_plane_fit`. The latter requires `qa_status:"trial"`.
* lidar `{lidar_id,serial,frame_id}` and camera
  `{serial,width,height,orientation:"raw"}` matching the selected session.
* explicit rigid `T_model_from_lidar`, column-vector convention in metres.
* ground_alignment `{plane_lidar:[a,b,c,d],ground_z_model_m:MEASURED}` with
  unit upward normal and T^{-T} plane matching `[0,0,1,-ground_z_model_m]`.
* intensity `{input_convention:"raw_measured",scale:MEASURED,offset:MEASURED}`;
  no default normalization or synthetic intensity.
* camera_input `undistort_raw_to_same_K`. Both modes use the proven front
  pinhole frustum. CL undistorts raw cam1 with its authorized K,D, resizes BGR
  to 1936x1216; the bundle performs RGB normalization and padding to 1952.
* evidence `{path:RELATIVE_JSON,sha256:DIGEST}`. The referenced measurement
  artifact must exactly contain all profile fields except evidence, binding
  the geometry, identities, ground and intensity conversion together. SHA256
  checks bind supplied measurement evidence; they do not independently prove
  that a survey was physically performed. Keep the survey records reviewable.

The profile and evidence are checked for changes before publishing. The
selected CalibrationSession must be current, authorize
`measurement_scope("cam1",lidar)=="local_direct"`, return no
measurement_errors, and provide its direct transform and matching intrinsics.
A visual-network route never substitutes for cam1's direct pair. Both L and CL
use this gate because the validated L preprocessing also uses the camera FOV.

Ground-plane trial profiles can explicitly define a virtual model_ref origin
and leveled forward/up axes, without claiming a measured vehicle base/CAD
frame. Their fitted plane, model ground height, transform and evidence must
still be consistent, and direct cam1 pair authorization still applies. No
height, transform or intensity conversion is inferred by the adapter. The
existing numeric intensity checks accept an explicit scale 1/offset 0; this
does not establish training-domain equivalence or vehicle detection accuracy.

Geometry provenance in results/status and cam1 projections includes
measurement_method and qa_status. A ground_plane_fit profile always propagates
trial, so the GUI should label it **试运行**. Existing surveyed/target_fit profiles
may omit qa_status; provenance returns null rather than inventing approval.
Profile generation and selecting a default configuration belong to the
deployment workflow, not this adapter.

Input details
-------------

The camera reader uses the existing immutable frame/hash/header validation and
a nonblocking publication lock. Complete cloud history is limited to eight
slots/one second; nearest host-monotonic timestamp plus scan uncertainty must
pass max_time_delta_s. The payload is hash checked, its NPZ/NPY headers and
expanded size are checked before allocation, and metadata is compared with the
manifest. Stopped/other-boot/expired history does not fall back to latest NPZ.

The updated full-cloud bridge preserves optional measured intensity in the same
immutable atomic NPZ as XYZ. `CloudFrame.intensity` defaults to None and is not
required by YOLO/ranging. Without intensity, the original two-member NPZ and
JSON metadata are unchanged. With it, an additional numeric N-vector
`intensity.npy` and metadata `intensity_convention:"raw_measured"` are present;
arrays are never serialized into JSON. load_cloud, save_cloud, stdout framing,
remote byte forwarding and bounded cloud history retain the same samples and
identity/timing, including NaNs. The BEV gate rejects nonfinite samples.

The source at
`calibration_system/integrated_calibration/drivers/hesai_at128/src/bridge.cc`
declares FLOAT32 `intensity` at lines 146–152 and copies each published
`p.intensity` at line 169. Thus the checked-in AT128/QT128 driver provides the
attribute; the updated Python bridge no longer drops it. No driver was changed
or restarted. PointCloud2 intensity/reflection/reflectivity accepts the eight
standard numeric PointField datatypes, either byte order, padded organized rows
and unaligned offsets. Duplicate/ambiguous names, invalid counts and overlapping
spans fail. Missing intensity remains None; no zeros or normalization are added.
The original pointcloud2_xyz decoder and XYZ association arithmetic are unchanged.

Older XYZ-only payloads remain readable and honestly report
`needs_input: measured_intensity_missing_xyz_only_exchange`. Providing intensity
removes that particular input blocker; measured model-reference/ground geometry
and an explicit intensity conversion are still required for live inference.
Metadata and input hashes are preserved. Nonfinite,
empty, preview, wrong-device, wrong-clock and out-of-frustum inputs fail closed.
No fusion of the two LiDARs or fallback from CL to L is implicit.

For existing field recordings, set recording_root in config, then select:

```json
{"version":1,"enabled":true,"mode":"L","source":"replay","replay_kind":"recorded","recorded_frame":"frames/00000001-cam1.json"}
```

This consumes the existing field_record per-frame JSON, relative image path,
cloud path/hash/metadata and history_generation without republishing or
relabeling its clocks. It verifies the saved image/cloud hashes and size and
uses the same geometry and intensity gates as live. Source is always replay;
recorded receive timestamps are never aged against this boot. Current recordings
with XYZ only honestly remain needs_input until measured XYZI is available.
The field recorder and replay share a bounded XYZ/optional-intensity archive
validator. They check member uniqueness, expanded sizes, NPY headers, numeric
shape and measured-intensity convention, while preserving original archive
bytes, byte order, NaNs and device/time metadata. XYZ-only recordings stay
supported; absent intensity is never synthesized.

The frozen checkpoint SHA256 is pinned to
`3103e01c9d4173ac8d1959ffe8a4cb6523b63210fe80f8d25de715b64352297d`.
Strict tensor loading remains the bundle's responsibility. A load failure has
bounded retry backoff and never yields boxes. GPU equivalence and Thor timing
are recorded in `data/bev/verification/thor-fp32.json`: all five fixtures in both
L/CL passed FP32 on NVIDIA Thor with PyTorch 2.10.0+cu130, with TF32 disabled.
Preprocessing matched and maximum absolute box differences stayed below
0.000004. The real service fixture inference is recorded separately in
`data/bev/verification/service-fixture/`: CL 00000 produced 21 boxes with
inference_executed true. These are dataset replay validations; they do not
establish vehicle accuracy or capture-to-GUI latency. CPU contract tests are
separate from those GPU artifacts.

Physical handoff
----------------

No live hardware is started by this worker. Stopped/expired cloud history is
unavailable even when old payload files remain. Missing measured model geometry
continues to report needs_geometry, with empty boxes and no model load.

When the physical setup is available, a calibration technician needs to:

* Establish the model reference origin, heading and ground height relative to
  the installed LiDAR. A level ground plane alone cannot establish that frame.
* Confirm the authorized direct cam1/LiDAR calibration matches the mounted
  devices, image geometry and lens handling; reuse accepted calibration when
  it remains current rather than recalibrating by default.
* Record fresh paired cam1/full-cloud data, verify measured intensity against
  the model's training convention, and establish the timing uncertainty.
* Check real-scene frustum/projection, detection behavior, capture-to-display
  timing, and stream loss/recovery before declaring live acceptance.

The technician's calibration workflow should produce the reviewed profile and
its evidence. The operator selects that approved profile and L/CL or replay;
raw transforms, ground-plane coefficients and intensity scale/offset do not
belong in routine UI inputs. No default survey or identity alignment is supplied.
