"""Driver-independent radar records used by the BEV algorithm core."""

from dataclasses import dataclass
from math import isfinite
from typing import Optional, Tuple


Vector2 = Tuple[float, float]
Vector3 = Tuple[float, float, float]
OptionalVector3 = Tuple[
    Optional[float], Optional[float], Optional[float]]
ClassProbabilities = Tuple[Tuple[str, float], ...]


@dataclass(frozen=True)
class RadarDetection:
    """One normalized ARS548 detection in SI units."""

    stamp_ns: int
    frame_id: str
    position_xyz: Vector3
    range_m: float
    azimuth_rad: float
    elevation_rad: float
    radial_velocity_mps: float
    rcs_dbsm: float
    confidence: Optional[float]
    measurement_id: int
    object_id: Optional[int]
    classification: int
    invalid_flags: int

    @property
    def valid_measurement(self):
        """Return whether required geometric and Doppler fields are valid."""
        required_mask = 0x01 | 0x04 | 0x10 | 0x40
        return (
            self.invalid_flags & required_mask == 0 and
            all(isfinite(value) for value in (
                *self.position_xyz,
                self.range_m,
                self.azimuth_rad,
                self.elevation_rad,
                self.radial_velocity_mps,
            ))
        )


@dataclass(frozen=True)
class RadarObjectValidity:
    """Independent validity state for an object record."""

    position: bool
    relative_velocity: bool
    absolute_velocity: bool
    relative_acceleration: bool
    absolute_acceleration: bool
    existence: bool
    size: bool


@dataclass(frozen=True)
class RadarObject:
    """One normalized ARS548 tracked object in SI units."""

    stamp_ns: int
    frame_id: str
    object_id: int
    age: int
    position_xyz: Vector3
    orientation_yaw_rad: float
    relative_velocity_xy: Vector2
    absolute_velocity_xy: Vector2
    relative_acceleration_xy: Vector2
    absolute_acceleration_xy: Vector2
    existence_probability: Optional[float]
    classification_probabilities: ClassProbabilities
    size_lwh: OptionalVector3
    movement_status: int
    measurement_status: int
    position_reference: int
    validity: RadarObjectValidity
