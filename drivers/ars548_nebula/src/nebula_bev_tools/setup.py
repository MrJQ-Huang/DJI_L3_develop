from setuptools import find_packages, setup


package_name = 'nebula_bev_tools'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name],
        ),
        ('share/' + package_name, ['package.xml']),
        (
            'share/' + package_name + '/config',
            [
                'config/nebula_detection_only_bev.yaml',
                'config/nebula_bev_export.yaml',
                'config/nebula_object_baseline.yaml',
                'config/nebula_temporal_bev.yaml',
                'config/recording_profile.yaml',
                'config/fixed_platform_initial_extrinsics.yaml',
                'config/corner_reflector.yaml',
            ],
        ),
        (
            'share/' + package_name + '/launch',
            [
                'launch/nebula_object_baseline.launch.py',
                'launch/nebula_object_packet_regression.launch.py',
                'launch/nebula_packet_bev_regression.launch.py',
                'launch/nebula_dataset_export.launch.py',
                'launch/nebula_bev_visualization.launch.py',
                'launch/nebula_temporal_bev.launch.py',
                'launch/fixed_platform_initial_tf.launch.py',
                'launch/fixed_platform_initial_bev.launch.py',
            ],
        ),
        (
            'share/' + package_name + '/docs',
            [
                'docs/STAGE3_STAGE4_STATUS.md',
                'docs/UNIFIED_INTERFACE_DESIGN.md',
                'docs/FIXED_PLATFORM_INITIAL_CALIBRATION.md',
            ],
        ),
        (
            'share/' + package_name + '/rviz',
            [
                'rviz/nebula_bev.rviz',
                'rviz/corner_reflector.rviz',
            ],
        ),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='zgx',
    maintainer_email='zgx@example.com',
    description='Nebula-native Radar-BEV processing for ARS548 data.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'multi_channel_bev_node = '
            'nebula_bev_tools.multi_channel_bev_node:main',
            'temporal_bev_node = '
            'nebula_bev_tools.temporal_bev_node:main',
            'bev_exporter_node = '
            'nebula_bev_tools.bev_exporter_node:main',
            'bag_audit = nebula_bev_tools.bag_audit:main',
            'dataset_manifest = nebula_bev_tools.dataset_manifest:main',
            'offline_training_export = '
            'nebula_bev_tools.offline_training_export:main',
            'object_bev_grid_node = '
            'nebula_bev_tools.object_bev_grid_node:main',
            'object_markers_node = '
            'nebula_bev_tools.object_markers_node:main',
            'object_baseline_regression_node = '
            'nebula_bev_tools.object_baseline_regression_node:main',
            'nebula_bev_regression_node = '
            'nebula_bev_tools.nebula_bev_regression_node:main',
            'corner_reflector_node = '
            'nebula_bev_tools.corner_reflector_node:main',
        ],
    },
)
