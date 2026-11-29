# GUI worker integration

```python
from calibration_system.perception.calibration import load_session
from calibration_system.perception.fusion import FusionEngine, load_cloud

calibration = load_session(session_path)
engine = FusionEngine(calibration, max_time_delta_s=0.10, min_points=6)
result["detections"] = engine.fuse(request, result["detections"], clouds)
```

- `load_session(path: str | Path) -> CalibrationSession`
- `FusionEngine(calibration: CalibrationSession, max_time_delta_s: float=0.10, *, min_points: int=6)`
- `engine.fuse(request: dict, detections: list[dict], clouds: Iterable[CloudFrame]=()) -> list[dict]`
- `CloudFrame(xyz, lidar_id, serial, frame_id, timestamp, clock_domain, full_resolution=False, unit="m", up_vector=None, ground_plane=None, timestamp_uncertainty_s=0.0, source="unspecified", ros_header_timestamp=None, received_unix=None)`
- `load_cloud(path) -> CloudFrame`, `save_cloud(path, cloud) -> None`
- `project_cloud(xyz, camera, transform) -> (pixels, camera_points, original_indices)`
- `read_rosbag(path, *, topic, lidar_id, serial, clock_domain, timestamp_source="header", up_vector=None, ground_plane=None) -> Iterator[CloudFrame]`

No cloud means null distance. Supply **complete** XYZ, verified identity/frame,
an explicit clock domain, and a known up vector or ground plane. The engine
does not treat a transform's existence as proof that calibration is valid.
Result fields follow contract V1: `distance_m`, `distance_quality`, `position_m`,
`lidar_id`; position/range are relative to the camera optical origin.

Subprocess commands: `python -m calibration_system.perception.fusion.bridge --help`
and `python -m calibration_system.perception.fusion.replay --help`.
Host hardware lifecycle: `scripts/perception/lidar.sh probe|sample|start|stop|status --lidar AT128`;
probe/sample/start additionally require `--session`. Add `--start-driver` to launch
the original existing driver. Exact worker files: `<runtime>/clouds/AT128.npz`
and `<runtime>/clouds/QT128.npz`. `timestamp` stays host_monotonic; the added
ROS-header/Unix fields are diagnostics, never implicit clock conversions.
See [完整接入文档](../../../docs/perception/fusion.md) for clock/identity requirements,
real-session audit, reasons for rejecting a distance, and offline pair manifests.
