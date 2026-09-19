from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from pathlib import Path


def generate_launch_description():
    default_config = str(
        Path(get_package_share_directory('nebula_bev_tools')) /
        'config' / 'nebula_temporal_bev.yaml')
    config_argument = DeclareLaunchArgument(
        'config_file',
        default_value=default_config,
        description='Path to the temporal Radar-BEV parameter file.',
    )
    node = Node(
        package='nebula_bev_tools',
        executable='temporal_bev_node',
        name='nebula_temporal_bev',
        output='screen',
        parameters=[LaunchConfiguration('config_file')],
    )
    return LaunchDescription([config_argument, node])
