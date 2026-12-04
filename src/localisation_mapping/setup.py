from setuptools import find_packages, setup

package_name = 'localisation_mapping'

setup(
    name=package_name,
    version='0.0.0',

    packages=find_packages(exclude=['test']),

    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name]
        ),
        (
            'share/' + package_name,
            ['package.xml']
        ),
        (
            'share/' + package_name + '/launch',
            [
                'launch/slam_mapping.launch.py',
                'launch/particle_filter.launch.py',
                'launch/trial_localisation.launch.py',
            ]
        ),
        (
            'share/' + package_name + '/config',
            [
                'config/slam_params.yaml',
                'config/pf_params.yaml',
                'config/slam_localisation.yaml',
            ]
        ),
        (
            'share/' + package_name + '/maps',
            ['maps/group7_final.yaml', 'maps/group7_final.pgm']
        ),
    ],

    install_requires=['setuptools'],

    zip_safe=True,

    maintainer='sreya',
    maintainer_email='sxv358@student.bham.ac.uk',

    description=(
        'LiDAR-based SLAM mapping and particle filter '
        'localisation for autonomous search and rescue'
    ),

    license='TODO: License declaration',

    extras_require={
        'test': [
            'pytest',
        ],
    },

    entry_points={
        'console_scripts': [
            'occupancy_grid_mapper = '
            'localisation_mapping.occupancy_grid_mapper:main',
            'particle_filter_node = '
            'localisation_mapping.particle_filter_node:main',
            'pose_odom_node = '
            'localisation_mapping.pose_odom_node:main',
            'localisation_logger = '
            'localisation_mapping.localisation_logger:main',
            'match_logs = '
            'localisation_mapping.match_logs:main',
            'start_check = '
            'localisation_mapping.start_check:main',
            'metrics = '
            'localisation_mapping.metrics:main',
            'localisation_plots = '
            'localisation_mapping.plots:main',
        ],
    },
)
