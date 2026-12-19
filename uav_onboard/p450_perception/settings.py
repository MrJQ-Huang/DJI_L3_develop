"""Validation and defaults for live perception control."""

from dataclasses import dataclass, replace
import math

from fusion_tracker import normalize_extrinsics


@dataclass(frozen=True)
class Settings:
    enabled: bool = False
    lidar_backend: str = 'centerpoint'
    rgb_backend: str = 'yolo11s'
    sweeps: int = 3
    lidar_conf: float = 0.28
    rgb_conf: float = 0.35
    geom_assist: bool = True
    ceiling_z: float | None = 2.15
    map_ceiling_z: float | None = None
    map_stream: bool = False
    rgb_stream: bool = True
    max_cloud_points: int | None = None
    stream_credits: int = 0
    extrinsics: dict | None = None

    def update(self, fields):
        changes = {}
        for key, value in fields.items():
            if key in ('enabled', 'geom_assist', 'map_stream', 'rgb_stream'):
                if not isinstance(value, bool):
                    raise ValueError(f'{key} requires a boolean')
            elif key == 'sweeps':
                if type(value) is not int or not 1 <= value <= 5:
                    raise ValueError('sweeps must be 1 through 5')
            elif key == 'stream_credits':
                if type(value) is not int or not 0 <= value <= 16:
                    raise ValueError('stream_credits must be 0 through 16')
            elif key == 'max_cloud_points':
                if value is None:
                    changes[key] = None
                    continue
                if type(value) is not int or not 500 <= value <= 60000:
                    raise ValueError('max_cloud_points must be None or 500 through 60000')
            elif key in ('lidar_conf', 'rgb_conf', 'ceiling_z', 'map_ceiling_z'):
                if key in ('ceiling_z', 'map_ceiling_z') and value is None:
                    changes[key] = value
                    continue
                bounds = {'lidar_conf': (0.10, 0.80), 'rgb_conf': (0.15, 0.85), 'ceiling_z': (0.50, 30), 'map_ceiling_z': (0.50, 30)}
                low, high = bounds[key]
                if type(value) not in (float, int) or not math.isfinite(value) or not low <= value <= high:
                    raise ValueError(f'{key} must be between {low} and {high}')
            elif key in ('lidar_backend', 'rgb_backend'):
                options = (('centerpoint', 'pointpillars', 'geometric_only') if key == 'lidar_backend'
                           else ('yolo11s', 'yolo11n'))
                if value not in options:
                    raise ValueError(f'Unknown {key}: {value}')
            elif key == 'extrinsics':
                if not isinstance(value, dict):
                    raise ValueError('extrinsics requires an object')
                if 'translation_m' not in value:
                    value = {'translation_m': [value[k] for k in ('tx', 'ty', 'tz')],
                             'rotation_deg': [value[k] for k in ('roll', 'pitch', 'yaw')]}
                value = normalize_extrinsics(value)
            else:
                raise ValueError(f'Unknown setting: {key}')
            changes[key] = value
        return replace(self, **changes)
