"""Pure rigid transforms for normalized radar records."""

from dataclasses import replace
from math import atan2, cos, hypot, sin, sqrt


def _rotate(vector, quaternion):
    x, y, z = vector
    qx, qy, qz, qw = quaternion
    norm = sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if norm == 0.0:
        raise ValueError('Transform quaternion cannot have zero norm.')
    qx, qy, qz, qw = (
        qx / norm,
        qy / norm,
        qz / norm,
        qw / norm,
    )
    tx = 2.0 * (qy * z - qz * y)
    ty = 2.0 * (qz * x - qx * z)
    tz = 2.0 * (qx * y - qy * x)
    return (
        x + qw * tx + qy * tz - qz * ty,
        y + qw * ty + qz * tx - qx * tz,
        z + qw * tz + qx * ty - qy * tx,
    )


def _transform_point(point, translation, quaternion):
    rotated = _rotate(point, quaternion)
    return tuple(
        rotated[index] + translation[index] for index in range(3))


def _yaw_rotation(quaternion):
    direction = _rotate((1.0, 0.0, 0.0), quaternion)
    return atan2(direction[1], direction[0])


def transform_detection(record, target_frame, translation, quaternion):
    """Transform a normalized detection into target_frame."""
    line_of_sight = (
        cos(record.elevation_rad) * cos(record.azimuth_rad),
        cos(record.elevation_rad) * sin(record.azimuth_rad),
        sin(record.elevation_rad),
    )
    rotated_line = _rotate(line_of_sight, quaternion)
    position = _transform_point(
        record.position_xyz, translation, quaternion)
    horizontal = hypot(rotated_line[0], rotated_line[1])
    return replace(
        record,
        frame_id=target_frame,
        position_xyz=position,
        range_m=sqrt(sum(value * value for value in position)),
        azimuth_rad=atan2(rotated_line[1], rotated_line[0]),
        elevation_rad=atan2(rotated_line[2], horizontal),
    )


def transform_object(record, target_frame, translation, quaternion):
    """Transform a normalized tracked object into target_frame."""
    relative_velocity = _rotate(
        (*record.relative_velocity_xy, 0.0), quaternion)
    absolute_velocity = _rotate(
        (*record.absolute_velocity_xy, 0.0), quaternion)
    relative_acceleration = _rotate(
        (*record.relative_acceleration_xy, 0.0), quaternion)
    absolute_acceleration = _rotate(
        (*record.absolute_acceleration_xy, 0.0), quaternion)
    return replace(
        record,
        frame_id=target_frame,
        position_xyz=_transform_point(
            record.position_xyz, translation, quaternion),
        orientation_yaw_rad=(
            record.orientation_yaw_rad + _yaw_rotation(quaternion)),
        relative_velocity_xy=relative_velocity[:2],
        absolute_velocity_xy=absolute_velocity[:2],
        relative_acceleration_xy=relative_acceleration[:2],
        absolute_acceleration_xy=absolute_acceleration[:2],
    )
