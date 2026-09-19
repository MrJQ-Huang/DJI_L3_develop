from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    ExecuteProcess,
    IncludeLaunchDescription,
    RegisterEventHandler,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from pathlib import Path


def generate_launch_description():
    share = Path(get_package_share_directory('nebula_bev_tools'))
    nebula_share = Path(get_package_share_directory('nebula_continental'))
    bag_path = LaunchConfiguration('bag_path')
    output_dir = LaunchConfiguration('output_dir')
    scene_id = LaunchConfiguration('scene_id')
    split = LaunchConfiguration('split')
    overwrite = LaunchConfiguration('overwrite')
    target_frame = LaunchConfiguration('target_frame')
    use_fixed_platform_initial_tf = LaunchConfiguration(
        'use_fixed_platform_initial_tf')

    initial_tf = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(share / 'launch' / 'fixed_platform_initial_tf.launch.py')
        ),
        condition=IfCondition(use_fixed_platform_initial_tf),
    )

    decoder = Node(
        package='nebula_continental',
        executable='continental_ars548_ros_wrapper_node',
        name='nebula_continental_ars548',
        output='screen',
        parameters=[
            str(nebula_share / 'config' / 'ARS548.param.yaml'),
            {'launch_hw': False, 'object_frame': 'continental'},
        ],
    )
    single_frame = Node(
        package='nebula_bev_tools',
        executable='multi_channel_bev_node',
        name='nebula_detection_only_bev',
        output='screen',
        parameters=[
            str(share / 'config' / 'nebula_detection_only_bev.yaml'),
            {'target_frame': target_frame},
        ],
    )
    temporal = Node(
        package='nebula_bev_tools',
        executable='temporal_bev_node',
        name='nebula_temporal_bev',
        output='screen',
        parameters=[
            str(share / 'config' / 'nebula_temporal_bev.yaml'),
            {'target_frame': target_frame},
        ],
    )
    exporter = Node(
        package='nebula_bev_tools',
        executable='bev_exporter_node',
        name='nebula_bev_exporter',
        output='screen',
        parameters=[
            str(share / 'config' / 'nebula_bev_export.yaml'),
            {
                'output_dir': output_dir,
                'scene_id': scene_id,
                'split': split,
                'source_bag_path': bag_path,
                'overwrite': ParameterValue(
                    overwrite, value_type=bool),
            },
        ],
    )
    playback = ExecuteProcess(
        cmd=[
            'ros2',
            'bag',
            'play',
            bag_path,
            '--topics',
            '/nebula_packets',
        ],
        output='screen',
    )
    player = TimerAction(period=2.0, actions=[playback])
    stop_after_playback = RegisterEventHandler(OnProcessExit(
        target_action=playback,
        on_exit=[EmitEvent(event=Shutdown(
            reason='Dataset source bag playback finished.'))],
    ))
    return LaunchDescription([
        DeclareLaunchArgument('bag_path'),
        DeclareLaunchArgument('output_dir'),
        DeclareLaunchArgument('scene_id'),
        DeclareLaunchArgument('split', default_value='unassigned'),
        DeclareLaunchArgument('overwrite', default_value='false'),
        DeclareLaunchArgument('target_frame', default_value='continental'),
        DeclareLaunchArgument(
            'use_fixed_platform_initial_tf',
            default_value='false',
            description=(
                'Publish the provisional ground_base -> radar_front -> '
                'continental transform during fixed-platform export.')),
        initial_tf,
        decoder,
        single_frame,
        temporal,
        exporter,
        player,
        stop_after_playback,
    ])
