"""Adapter from TIER IV Nebula ARS548 messages to normalized records."""

from math import isfinite

from nebula_bev_tools.adapters.common import (
    class_probabilities,
    finite_vector,
    polar_to_cartesian,
    probability,
    stamp_to_ns,
)
from nebula_bev_tools.radar_types import (
    RadarDetection,
    RadarObject,
    RadarObjectValidity,
)


def _nebula_invalid_flags(source):
    """Pack Nebula validity booleans into the ARS548 protocol bit layout."""
    fields = (
        'invalid_distance',
        'invalid_distance_std',
        'invalid_azimuth',
        'invalid_azimuth_std',
        'invalid_elevation',
        'invalid_elevation_std',
        'invalid_range_rate',
        'invalid_range_rate_std',
    )
    flags = 0
    for bit, name in enumerate(fields):
        if bool(getattr(source, name)):
            flags |= 1 << bit
    return flags


def nebula_detection_list(message, apply_alignment_correction=True):
    """Convert a Nebula detection list to normalized records."""
    stamp_ns = stamp_to_ns(message.header)
    frame_id = str(message.header.frame_id)
    azimuth_correction = (
        float(message.alignment_azimuth_correction)
        if apply_alignment_correction else 0.0)
    elevation_correction = (
        float(message.alignment_elevation_correction)
        if apply_alignment_correction else 0.0)
    output = []
    for source in message.detections:
        range_m = float(source.range)
        azimuth = float(source.azimuth_angle) + azimuth_correction
        elevation = float(source.elevation_angle) + elevation_correction
        object_id = int(source.object_id)
        output.append(RadarDetection(
            stamp_ns=stamp_ns,
            frame_id=frame_id,
            position_xyz=polar_to_cartesian(
                range_m, azimuth, elevation),
            range_m=range_m,
            azimuth_rad=azimuth,
            elevation_rad=elevation,
            radial_velocity_mps=float(source.range_rate),
            rcs_dbsm=float(source.rcs),
            confidence=probability(source.raw_positive_predictive_value),
            measurement_id=int(source.measurement_id),
            object_id=None if object_id == 0 else object_id,
            classification=int(source.classification),
            invalid_flags=_nebula_invalid_flags(source),
        ))
    return tuple(output)


def nebula_object_list(message):
    """Convert a Nebula object list to normalized records."""
    stamp_ns = stamp_to_ns(message.header)
    frame_id = str(message.header.frame_id)
    output = []
    for source in message.objects:
        position = (
            float(source.position.x),
            float(source.position.y),
            float(source.position.z),
        )
        relative_velocity = (
            float(source.relative_velocity.x),
            float(source.relative_velocity.y),
        )
        absolute_velocity = (
            float(source.absolute_velocity.x),
            float(source.absolute_velocity.y),
        )
        relative_acceleration = (
            float(source.relative_acceleration.x),
            float(source.relative_acceleration.y),
        )
        absolute_acceleration = (
            float(source.absolute_acceleration.x),
            float(source.absolute_acceleration.y),
        )
        size = (
            float(source.shape_length_edge_mean),
            float(source.shape_width_edge_mean),
            None,
        )
        existence = probability(source.raw_existence_probability)
        output.append(RadarObject(
            stamp_ns=stamp_ns,
            frame_id=frame_id,
            object_id=int(source.object_id),
            age=int(source.age),
            position_xyz=position,
            orientation_yaw_rad=float(source.orientation),
            relative_velocity_xy=relative_velocity,
            absolute_velocity_xy=absolute_velocity,
            relative_acceleration_xy=relative_acceleration,
            absolute_acceleration_xy=absolute_acceleration,
            existence_probability=existence,
            classification_probabilities=class_probabilities(
                source, 'raw_classification_'),
            size_lwh=size,
            movement_status=int(source.status_movement),
            measurement_status=int(source.status_measurement),
            position_reference=int(source.position_reference),
            validity=RadarObjectValidity(
                position=finite_vector(*position),
                relative_velocity=finite_vector(*relative_velocity),
                absolute_velocity=finite_vector(*absolute_velocity),
                relative_acceleration=finite_vector(
                    *relative_acceleration),
                absolute_acceleration=finite_vector(
                    *absolute_acceleration),
                existence=existence is not None,
                size=all(
                    isfinite(value) and value > 0.0 for value in size[:2]),
            ),
        ))
    return tuple(output)
