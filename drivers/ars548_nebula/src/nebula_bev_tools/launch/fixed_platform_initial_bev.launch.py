"""Run Radar-BEV in the provisional fixed-platform ground_base frame."""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from pathlib import Path


def generate_launch_description():
    share = Path(get_package_share_directory('nebula_bev_tools'))
    initial_tf = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(share / 'launch' / 'fixed_platform_initial_tf.launch.py')
        )
    )
    single_frame = Node(
        package='nebula_bev_tools',
        executable='multi_channel_bev_node',
        name='nebula_detection_only_bev',
        output='screen',
        parameters=[
            str(share / 'config' / 'nebula_detection_only_bev.yaml'),
            {'target_frame': 'ground_base'},
        ],
    )
    temporal = Node(
        package='nebula_bev_tools',
        executable='temporal_bev_node',
        name='nebula_temporal_bev',
        output='screen',
        parameters=[
            str(share / 'config' / 'nebula_temporal_bev.yaml'),
            {'target_frame': 'ground_base'},
        ],
    )
    object_grid = Node(
        package='nebula_bev_tools',
        executable='object_bev_grid_node',
        name='nebula_object_bev_grid',
        output='screen',
        parameters=[
            str(share / 'config' / 'nebula_object_baseline.yaml'),
            {'target_frame': 'ground_base'},
        ],
    )
    object_markers = Node(
        package='nebula_bev_tools',
        executable='object_markers_node',
        name='nebula_object_markers',
        output='screen',
        parameters=[
            str(share / 'config' / 'nebula_object_baseline.yaml'),
            {'target_frame': 'ground_base'},
        ],
    )
    return LaunchDescription([
        initial_tf,
        single_frame,
        temporal,
        object_grid,
        object_markers,
    ])
