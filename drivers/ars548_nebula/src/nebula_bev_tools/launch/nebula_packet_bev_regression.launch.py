from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    ExecuteProcess,
    RegisterEventHandler,
    TimerAction,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from pathlib import Path


def generate_launch_description():
    bev_share = Path(get_package_share_directory('nebula_bev_tools'))
    nebula_share = Path(get_package_share_directory('nebula_continental'))
    bag_path = LaunchConfiguration('bag_path')
    output_path = LaunchConfiguration('output_path')
    target_messages = LaunchConfiguration('target_messages')

    decoder = Node(
        package='nebula_continental',
        executable='continental_ars548_ros_wrapper_node',
        name='nebula_continental_ars548',
        output='screen',
        parameters=[
            str(nebula_share / 'config' / 'ARS548.param.yaml'),
            {'launch_hw': False},
        ],
    )
    bev_node = Node(
        package='nebula_bev_tools',
        executable='multi_channel_bev_node',
        name='nebula_detection_only_bev',
        output='screen',
        parameters=[
            str(
                bev_share /
                'config' /
                'nebula_detection_only_bev.yaml'),
        ],
    )
    checker = Node(
        package='nebula_bev_tools',
        executable='nebula_bev_regression_node',
        name='nebula_bev_regression',
        output='screen',
        parameters=[{
            'output_path': output_path,
            'target_messages': ParameterValue(
                target_messages, value_type=int),
        }],
    )
    player = TimerAction(
        period=2.0,
        actions=[ExecuteProcess(
            cmd=[
                'ros2',
                'bag',
                'play',
                bag_path,
                '--topics',
                '/nebula_packets',
            ],
            output='screen',
        )],
    )
    stop_when_checked = RegisterEventHandler(OnProcessExit(
        target_action=checker,
        on_exit=[EmitEvent(event=Shutdown(
            reason='Nebula packet BEV regression finished.'))],
    ))
    return LaunchDescription([
        DeclareLaunchArgument(
            'bag_path',
            description='Nebula rosbag containing /nebula_packets.'),
        DeclareLaunchArgument(
            'output_path',
            default_value='/tmp/nebula_bev_regression.json'),
        DeclareLaunchArgument(
            'target_messages',
            default_value='100'),
        decoder,
        bev_node,
        stop_when_checked,
        checker,
        player,
    ])
