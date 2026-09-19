"""Shared conversion helpers for radar input adapters."""

from math import cos, isfinite, sin


CLASS_NAMES = (
    'car',
    'truck',
    'motorcycle',
    'bicycle',
    'pedestrian',
    'animal',
    'hazard',
    'unknown',
)


def stamp_to_ns(header):
    """Convert a ROS Header stamp to integer nanoseconds."""
    return int(header.stamp.sec) * 1_000_000_000 + int(
        header.stamp.nanosec)


def probability(raw_value):
    """Convert an ARS548 percentage to [0, 1], preserving invalid values."""
    value = float(raw_value)
    if not isfinite(value) or value < 0.0 or value > 100.0:
        return None
    return value / 100.0


def polar_to_cartesian(range_m, azimuth_rad, elevation_rad):
    """Convert an ARS548 polar detection to REP-103 Cartesian coordinates."""
    horizontal_range = range_m * cos(elevation_rad)
    return (
        horizontal_range * cos(azimuth_rad),
        horizontal_range * sin(azimuth_rad),
        range_m * sin(elevation_rad),
    )


def class_probabilities(message, prefix):
    """Read the eight common ARS548 classification percentages."""
    values = []
    for name in CLASS_NAMES:
        normalized = probability(getattr(message, prefix + name))
        values.append((name, normalized if normalized is not None else 0.0))
    return tuple(values)


def finite_vector(*values):
    """Return whether every component is finite."""
    return all(isfinite(float(value)) for value in values)
