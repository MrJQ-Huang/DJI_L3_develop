"""Publish the explicitly provisional fixed-platform ARS548 extrinsics."""

from launch import LaunchDescription
from launch_ros.actions import Node


def _static_transform(name, parent, child, xyz, rpy):
    return Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name=name,
        output='screen',
        arguments=[
            '--x', str(xyz[0]),
            '--y', str(xyz[1]),
            '--z', str(xyz[2]),
            '--roll', str(rpy[0]),
            '--pitch', str(rpy[1]),
            '--yaw', str(rpy[2]),
            '--frame-id', parent,
            '--child-frame-id', child,
        ],
    )


def generate_launch_description():
    ground_to_mount = _static_transform(
        'initial_ground_base_to_radar_front',
        'ground_base',
        'radar_front',
        (0.0, 0.0, 0.545),
        (0.0, 0.0, 0.0),
    )
    mount_to_sensor = _static_transform(
        'initial_radar_front_to_continental',
        'radar_front',
        'continental',
        (0.0, 0.0, 0.0),
        (0.0, 0.0, 0.0),
    )
    return LaunchDescription([ground_to_mount, mount_to_sensor])
