from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from pathlib import Path


def generate_launch_description():
    share = Path(get_package_share_directory('nebula_bev_tools'))
    parameters = str(share / 'config' / 'nebula_object_baseline.yaml')
    return LaunchDescription([
        Node(
            package='nebula_bev_tools',
            executable='object_bev_grid_node',
            name='nebula_object_bev_grid',
            output='screen',
            parameters=[parameters],
        ),
        Node(
            package='nebula_bev_tools',
            executable='object_markers_node',
            name='nebula_object_markers',
            output='screen',
            parameters=[parameters],
        ),
    ])
