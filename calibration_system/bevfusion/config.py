"""Independent BEVFusion configuration; safe to import without model libraries."""
from dataclasses import dataclass, field, fields, replace
from pathlib import Path
import re

from ..bev.protocol import finite, read_object
from ..bev.config import remap_path

ROOT = Path(__file__).resolve().parents[2]
PATH_FIELDS = ('source_dir', 'model_manifest', 'geometry_profile', 'calibration_session',
               'runtime_dir', 'exchange', 'clouds', 'recording_root', 'cl_validation_manifest',
               'runtime_optimization_manifest')


@dataclass(frozen=True)
class BevFusionConfig:
    source_dir: str = str(ROOT / 'data/bevfusion/workspaces/mmdetection3d')
    model_manifest: str | None = None
    geometry_profile: str | None = None
    calibration_session: str | None = None
    cl_enabled: bool = False
    cl_validation_manifest: str | None = None
    cl_image_policy: str = 'width_bottom'
    cl_static_geometry_cache: bool = False
    runtime_optimization_manifest: str | None = None
    runtime_dir: str = str(ROOT / 'data/bevfusion/runtime')
    exchange: str | None = None
    clouds: str = str(ROOT / 'data/perception/runtime/clouds')
    recording_root: str | None = None
    lidar_id: str = 'AT128'
    device: str = 'cuda:0'
    model_id: str = 'bevfusion_nuscenes'
    poll_interval_s: float = .1
    max_age_s: float = 1.
    max_time_delta_s: float = .1
    future_tolerance_s: float = .01
    max_file_bytes: int = 64 * 1024**2
    max_pixels: int = 16_000_000
    max_points: int = 2_000_000
    retry_interval_s: float = 5.
    path_mappings: dict = field(default_factory=dict)

    def __post_init__(self):
        if self.exchange is None:
            object.__setattr__(self, 'exchange', str(Path(self.runtime_dir) / 'frames'))
        for name in ('source_dir', 'runtime_dir', 'exchange', 'clouds', 'device', 'model_id'):
            if not isinstance(getattr(self, name), str) or not getattr(self, name):
                raise ValueError('invalid_config:' + name)
        for name in ('model_manifest', 'geometry_profile', 'calibration_session', 'recording_root',
                     'cl_validation_manifest', 'runtime_optimization_manifest'):
            value = getattr(self, name)
            if value is not None and (not isinstance(value, str) or not value):
                raise ValueError('invalid_config:' + name)
        if type(self.cl_enabled) is not bool:
            raise ValueError('invalid_config:cl_enabled')
        if type(self.cl_static_geometry_cache)is not bool:
            raise ValueError('invalid_config:cl_static_geometry_cache')
        if self.cl_static_geometry_cache:
            raise ValueError('static_geometry_cache_not_qualified_for_runtime')
        if self.cl_enabled and self.cl_validation_manifest is None:
            raise ValueError('cl_validation_manifest_required_when_enabled')
        if self.cl_image_policy not in ('official_bottom', 'center_fill', 'width_bottom'):
            raise ValueError('invalid_config:cl_image_policy')
        if not re.fullmatch(r'[A-Za-z0-9_-]{1,64}', self.lidar_id):
            raise ValueError('invalid_lidar_id')
        for name, low, high in (('poll_interval_s', .02, 5), ('max_age_s', .01, 30),
                                ('max_time_delta_s', .001, 1), ('future_tolerance_s', 0, .05),
                                ('retry_interval_s', 1, 300)):
            if not finite(getattr(self, name)) or not low <= getattr(self, name) <= high:
                raise ValueError('invalid_config:' + name)
        for name, high in (('max_file_bytes', 256 * 1024**2), ('max_pixels', 40_000_000), ('max_points', 8_000_000)):
            value = getattr(self, name)
            if type(value) is not int or not 1 <= value <= high:
                raise ValueError('invalid_config:' + name)
        if (not isinstance(self.path_mappings, dict) or any(
                not isinstance(k, str) or not isinstance(v, str)
                or not Path(k).is_absolute() or not Path(v).is_absolute()
                or '..' in Path(k).parts or '..' in Path(v).parts for k, v in self.path_mappings.items())):
            raise ValueError('invalid_path_mappings')
        old_root = ROOT / 'data/bev'
        for name in ('runtime_dir', 'exchange', 'geometry_profile'):
            value = getattr(self, name)
            if value and Path(value).resolve().is_relative_to(old_root.resolve()):
                raise ValueError('BEVFusion must not reuse old BEV runtime/exchange/geometry')
        protected = (ROOT/'data/perception', ROOT/'data/calibration_integrated')
        for name in ('runtime_dir','exchange'):
            if any(Path(getattr(self,name)).resolve().is_relative_to(p.resolve()) for p in protected):
                raise ValueError('BEVFusion output must not overlap YOLO or calibration data')
        if Path(self.exchange).resolve() != (Path(self.runtime_dir).resolve() / 'frames'):
            raise ValueError('BEVFusion exchange must be its own runtime/frames')
        if Path(self.runtime_dir).resolve().is_relative_to(Path(self.clouds).resolve()):
            raise ValueError('runtime must not write inside device cloud input')

    def mapped(self):
        return replace(self, **{name: remap_path(getattr(self, name), self.path_mappings) for name in PATH_FIELDS})

    @classmethod
    def from_file(cls, path, *, path_mappings=None):
        path = Path(remap_path(str(path), path_mappings or {})).resolve()
        value = read_object(path)
        version = value.pop('version', None)
        if type(version) is not int or version != 1:
            raise ValueError('unsupported_config_version')
        if set(value) - {f.name for f in fields(cls)}:
            raise ValueError('unknown_config_fields')
        for name in PATH_FIELDS:
            if value.get(name) and not Path(value[name]).is_absolute():
                value[name] = str((path.parent / value[name]).resolve())
        value['path_mappings'] = dict(value.get('path_mappings', {}), **(path_mappings or {}))
        return cls(**value).mapped()
