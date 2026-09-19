# Unified Radar Interface Design

Status: Stage 2 adapter boundary implemented on 2026-07-17.

## Architecture Decision

Two options were reviewed:

| Option | Benefits | Costs and risks | Decision |
|---|---|---|---|
| New ROS 2 custom `RadarDetection[]`/`RadarObject[]` messages | Observable with ROS tools, recordable, language neutral, clean node boundary | Adds a message package and serialization hop; creates another public schema before Nebula fields are verified | Defer until a cross-process normalized topic is demonstrably needed. |
| Driver adapters plus pure internal structures | Minimal dependencies, direct unit tests, no serialization hop, keeps current BEV execution model | Internal records are not directly visible as ROS topics; C++ records would force a rewrite of the current Python core | Selected, using typed Python dataclasses first. Do not rewrite working Python BEV in C++ during migration. |

The selected boundary is:

```text
ars548_messages/ObjectList or DetectionList --- ars548_ros_adapter ---+
                                                                  |
continental_msgs/* ---------------- nebula_ars548_adapter --------+-- normalized records
                                                                  |
                                                                  +-- existing BEV core
```

Adapters may depend on driver packages. Normalized models and BEV algorithms
must not import either `ars548_messages` or `continental_msgs`.

## Normalized Records

All floating-point physical quantities use SI units. Angles are radians. The
coordinate convention is REP-103 (`x` forward, `y` left, `z` up) only after the
adapter verifies the source convention. Invalid source fields become `None` or
an explicit validity flag; they must never silently become zero.

### RadarDetection

| Field | Type/unit | Rule |
|---|---|---|
| `stamp_ns` | integer nanoseconds | Preserve source sensor/header time and document policy. |
| `frame_id` | string | Source sensor frame; no fabricated `base_link`. |
| `position_xyz` | m | Cartesian position derived or copied after convention validation. |
| `range`, `azimuth`, `elevation` | m, rad, rad | Preserve original polar measurement. |
| `radial_velocity` | m/s | Signed source range rate; sign convention documented by adapter test. |
| `rcs_dbsm` | dBsm | Raw source RCS, no hidden normalization. |
| `confidence` | `[0,1]` or `None` | ARS548 PPV divided by 100 after validity check. |
| `measurement_id`, `object_id` | integer or `None` | Preserve source identifiers without reindexing. |
| `classification` | normalized enum/raw code | Store normalized value and retain raw code in metadata if needed. |
| `invalid_flags` | integer | Preserve original bit field. |

### RadarObject

| Field | Type/unit | Rule |
|---|---|---|
| `stamp_ns`, `frame_id`, `object_id`, `age` | ns/string/integer | Preserve source identity and timing. |
| `position_xyz`, `orientation_yaw` | m, rad | Source sensor frame until tf2 stage. |
| `relative_velocity_xy`, `absolute_velocity_xy` | m/s or `None` | Keep relative and absolute velocities distinct. |
| `acceleration_xy` | m/s2 or `None` | Specify relative/absolute source in adapter metadata. |
| `existence_probability` | `[0,1]` or `None` | Normalize percent only when valid. |
| `classification_probabilities` | normalized map | Preserve all available class scores. |
| `size_lwh` | m or `None` | Never invent missing dimensions. |
| `movement_status` | normalized enum/raw code | Preserve raw source value for parity checks. |
| `validity` | named validity record | Position, velocity, size and existence validity remain independent. |

## File-Level Migration Plan

1. Add `radar_types.py` containing frozen dataclasses and validation helpers.
2. Add `adapters/ars548_ros_adapter.py` with unit-tested legacy conversions.
3. Inspect the pinned Nebula release and actual `continental_msgs` definitions.
4. Add `adapters/nebula_ars548_adapter.py` only from verified message fields.
5. Extract detection/object rasterization from `multi_channel_bev_node.py` into
   `multi_channel_bev_core.py`; retain all current formulas and tests.
6. Refactor ObjectList marker/grid nodes to accept normalized `RadarObject`
   records internally while preserving their ROS topics and outputs.
7. Move driver-specific ROS subscriptions into thin input nodes or selectable
   adapter factories. Do not make BEV core import driver message packages.
8. Run the Stage 0 legacy bag regression after every migration step.
9. Add equivalent Nebula packet replay regression before changing the formal
   driver default.

## Required Adapter Parity Tests

- range/azimuth/elevation to Cartesian conversion
- range-rate sign and projected velocity
- RCS and PPV units/ranges
- object ID, age and existence probability
- independent invalid flags
- size/orientation and relative/absolute velocity
- sensor timestamp versus host timestamp
- frame convention and expected topic frequency

Nebula field names, bin layouts and firmware behavior must be read from the
pinned source/release and hardware output. They are not inferred in this design.

## Stage 2 Implementation

Implemented files:

- `radar_types.py`: immutable driver-independent Detection/Object records.
- `adapters/common.py`: timestamp, probability, Cartesian and class helpers.
- `adapters/ars548_ros_adapter.py`: legacy fixed-array conversions.
- `adapters/nebula_ars548_adapter.py`: Nebula dynamic-array conversions and
  validity-boolean packing.
- `test/test_radar_adapters.py`: equivalent-message parity and edge-case tests.

The adapters intentionally use structural message access rather than importing
driver message classes. ROS subscription nodes may depend on a driver package,
but adapter tests and the normalized BEV core do not.

Implemented normalization rules:

- SI units and integer nanosecond timestamps.
- PPV, existence and class percentages become `[0, 1]`.
- Values outside `[0, 100]` become `None` instead of being clamped.
- Nebula detection validity booleans are packed into the legacy ARS548 bit
  layout so filtering is driver-independent.
- Alignment corrections are applied consistently by both detection adapters.
- Legacy fixed-size arrays are sliced by their reported item count.
- Relative and absolute velocity/acceleration remain separate.
- Missing object height remains explicit as `None`; no vehicle height is
  fabricated.

Verification:

- all BEV tests: 18 passed
- adapter parity tests: 4 passed
- flake8: no findings
- `ars548_bev_tools` package build: passed

The next migration step is to extract rasterization into a normalized-record
core and add thin selectable ROS subscription nodes. Existing legacy topics and
Stage 0 regression outputs must remain unchanged.
