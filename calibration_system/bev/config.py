"""Explicit configuration; no identity transforms, session discovery or SDKs."""
from dataclasses import dataclass, field, fields, replace
from pathlib import Path

from .protocol import finite, read_object

PATH_FIELDS = ("runtime_dir", "exchange", "clouds", "bundle_dir", "bundle_zip",
               "calibration_session", "geometry_profile", "recording_root", "image_engine_manifest", "model_adapter_manifest")


def remap_path(value, mappings):
    if value is None:
        return None
    path = Path(value)
    for source, target in sorted(mappings.items(), key=lambda item: len(item[0]), reverse=True):
        source = Path(source)
        if path.is_absolute() and path.is_relative_to(source):
            return str(Path(target) / path.relative_to(source))
    return value


@dataclass(frozen=True)
class BevConfig:
    runtime_dir: str = "data/bev/runtime"
    exchange: str = "data/bev/runtime/frames"
    clouds: str = "data/perception/runtime/clouds"
    bundle_dir: str = "data/bev/workspaces/20261105/bev_vehicle_bundle"
    bundle_zip: str = "/home/agpc/Desktop/BEV_L_CL_部署包_20261105.zip"
    calibration_session: str | None = None
    geometry_profile: str | None = None
    recording_root: str | None = None
    image_engine_manifest: str | None = None
    image_engine_required: bool = False
    model_adapter_manifest: str | None = None
    lidar_id: str = "AT128"
    model_id: str = "frozen_six_mode"
    device: str = "cuda:0"
    poll_interval_s: float = .1
    max_age_s: float = 1.
    max_time_delta_s: float = .1
    future_tolerance_s: float = .01
    max_file_bytes: int = 64 * 1024 * 1024
    max_pixels: int = 16_000_000
    max_points: int = 2_000_000
    retry_interval_s: float = 5.
    path_mappings: dict = field(default_factory=dict)
    latest_successor: bool = False

    def __post_init__(self):
        import re
        if (not isinstance(self.path_mappings, dict)
                or any(not isinstance(k, str) or not isinstance(v, str)
                       or not Path(k).is_absolute() or not Path(v).is_absolute()
                       or ".." in Path(k).parts or ".." in Path(v).parts
                       for k, v in self.path_mappings.items())):
            raise ValueError("invalid_path_mappings")
        for key in ("runtime_dir", "exchange", "clouds", "bundle_dir", "bundle_zip", "model_id", "device"):
            if not isinstance(getattr(self, key), str) or not getattr(self, key):
                raise ValueError("invalid_config:" + key)
        for key in ("calibration_session", "geometry_profile", "recording_root", "image_engine_manifest", "model_adapter_manifest"):
            v = getattr(self, key)
            if v is not None and (not isinstance(v, str) or not v):
                raise ValueError("invalid_config:" + key)
        if type(self.image_engine_required) is not bool:
            raise ValueError("invalid_config:image_engine_required")
        if type(self.latest_successor) is not bool:
            raise ValueError("invalid_config:latest_successor")
        if self.image_engine_required and self.image_engine_manifest is None:
            raise ValueError("image_engine_required_without_manifest")
        if not isinstance(self.lidar_id, str) or not re.fullmatch(r"[A-Za-z0-9_-]{1,64}", self.lidar_id):
            raise ValueError("invalid_lidar_id")
        for key, low, high in (("poll_interval_s", .02, 5), ("max_age_s", .01, 30),
                               ("max_time_delta_s", .001, 1), ("future_tolerance_s", 0, .05),
                               ("retry_interval_s", 1, 300)):
            v = getattr(self, key)
            if not finite(v) or not low <= v <= high:
                raise ValueError("invalid_config:" + key)
        for key, high in (("max_file_bytes", 256 * 1024**2), ("max_pixels", 40_000_000),
                          ("max_points", 8_000_000)):
            v = getattr(self, key)
            if type(v) is not int or not 1 <= v <= high:
                raise ValueError("invalid_config:" + key)

    def mapped(self):
        return replace(self, **{k: remap_path(getattr(self, k), self.path_mappings) for k in PATH_FIELDS})

    @classmethod
    def from_file(cls, path, *, path_mappings=None):
        path = remap_path(str(path), path_mappings or {})
        value = read_object(path)
        version = value.pop("version", None)
        if type(version) is not int or version != 1:
            raise ValueError("unsupported_config_version")
        if set(value) - {f.name for f in fields(cls)}:
            raise ValueError("unknown_config_fields")
        # Relative paths are relative to the config file, independent of cwd.
        for key in PATH_FIELDS:
            if value.get(key) and not Path(value[key]).is_absolute():
                value[key] = str((Path(path).resolve().parent / value[key]).resolve())
        value["path_mappings"] = dict(value.get("path_mappings", {}), **(path_mappings or {}))
        return cls(**value).mapped()
