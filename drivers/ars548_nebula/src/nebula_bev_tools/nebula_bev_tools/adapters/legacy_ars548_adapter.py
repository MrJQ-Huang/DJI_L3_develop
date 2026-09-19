"""Adapter from robotics-upo/ars548_ros messages to normalized records."""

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


def legacy_detection_list(message, apply_alignment_correction=True):
    """Convert a legacy DetectionList without retaining driver message types."""
    stamp_ns = stamp_to_ns(message.header)
    frame_id = str(message.header.frame_id)
    count = min(
        int(message.list_numofdetections),
        len(message.list_detections),
    )
    azimuth_correction = (
        float(message.aln_azimuthcorrection)
        if apply_alignment_correction else 0.0)
    elevation_correction = (
        float(message.aln_elevationcorrection)
        if apply_alignment_correction else 0.0)
    output = []
    for source in message.list_detections[:count]:
        range_m = float(source.f_range)
        azimuth = float(source.f_azimuthangle) + azimuth_correction
        elevation = float(source.f_elevationangle) + elevation_correction
        object_id = int(source.u_objectid)
        output.append(RadarDetection(
            stamp_ns=stamp_ns,
            frame_id=frame_id,
            position_xyz=polar_to_cartesian(
                range_m, azimuth, elevation),
            range_m=range_m,
            azimuth_rad=azimuth,
            elevation_rad=elevation,
            radial_velocity_mps=float(source.f_rangerate),
            rcs_dbsm=float(source.s_rcs),
            confidence=probability(source.u_positivepredictivevalue),
            measurement_id=int(source.u_measurementid),
            object_id=None if object_id == 0 else object_id,
            classification=int(source.u_classification),
            invalid_flags=int(source.u_invalidflags),
        ))
    return tuple(output)


def legacy_object_list(message):
    """Convert a legacy ObjectList without retaining driver message types."""
    stamp_ns = stamp_to_ns(message.header)
    frame_id = str(message.header.frame_id)
    count = min(
        int(message.objectlist_numofobjects),
        len(message.objectlist_objects),
    )
    output = []
    for source in message.objectlist_objects[:count]:
        position = (
            float(source.u_position_x),
            float(source.u_position_y),
            float(source.u_position_z),
        )
        relative_velocity = (
            float(source.f_dynamics_relvel_x),
            float(source.f_dynamics_relvel_y),
        )
        absolute_velocity = (
            float(source.f_dynamics_absvel_x),
            float(source.f_dynamics_absvel_y),
        )
        relative_acceleration = (
            float(source.f_dynamics_relaccel_x),
            float(source.f_dynamics_relaccel_y),
        )
        absolute_acceleration = (
            float(source.f_dynamics_absaccel_x),
            float(source.f_dynamics_absaccel_y),
        )
        size = (
            float(source.u_shape_length_edge_mean),
            float(source.u_shape_width_edge_mean),
            None,
        )
        existence = probability(source.u_existence_probability)
        output.append(RadarObject(
            stamp_ns=stamp_ns,
            frame_id=frame_id,
            object_id=int(source.u_id),
            age=int(source.u_age),
            position_xyz=position,
            orientation_yaw_rad=float(source.u_position_orientation),
            relative_velocity_xy=relative_velocity,
            absolute_velocity_xy=absolute_velocity,
            relative_acceleration_xy=relative_acceleration,
            absolute_acceleration_xy=absolute_acceleration,
            existence_probability=existence,
            classification_probabilities=class_probabilities(
                source, 'u_classification_'),
            size_lwh=size,
            movement_status=int(source.u_statusmovement),
            measurement_status=int(source.u_statusmeasurement),
            position_reference=int(source.u_position_reference),
            validity=RadarObjectValidity(
                position=(
                    int(source.u_position_invalidflags) == 0 and
                    finite_vector(*position)),
                relative_velocity=(
                    int(source.u_dynamics_relvel_invalidflags) == 0 and
                    finite_vector(*relative_velocity)),
                absolute_velocity=(
                    int(source.u_dynamics_absvel_invalidflags) == 0 and
                    finite_vector(*absolute_velocity)),
                relative_acceleration=(
                    int(source.u_dynamics_relaccel_invalidflags) == 0 and
                    finite_vector(*relative_acceleration)),
                absolute_acceleration=(
                    int(source.u_dynamics_absaccel_invalidflags) == 0 and
                    finite_vector(*absolute_acceleration)),
                existence=(
                    int(source.u_existence_invalidflags) == 0 and
                    existence is not None),
                size=(
                    int(source.u_shape_length_edge_invalidflags) == 0 and
                    int(source.u_shape_width_edge_invalidflags) == 0 and
                    all(isfinite(value) and value > 0.0 for value in size[:2])),
            ),
        ))
    return tuple(output)
