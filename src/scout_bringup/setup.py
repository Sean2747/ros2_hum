from setuptools import find_packages, setup
from glob import glob
import os

package_name = 'scout_bringup'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
            glob(os.path.join('launch', '*.launch.py')))
    ],

    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='sccoutmini',
    maintainer_email='sccoutmini@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            #"nav_pose_publisher = scout_bringup.nav_pose_publisher:main",
            "nav_waypoint_publisher = scout_bringup.nav_waypoint_publisher:main",
            "pose_tracker = scout_bringup.pose_tracker:main",
            "grid_tracker = scout_bringup.grid_tracker:main",
            "map_reader = scout_bringup.map_reader:main",
            "graph_subscriber = scout_bringup.graph_subscriber:main",
            #"graph_bfs = scout_bringup.graph_bfs:main",
            "graph_dfs = scout_bringup.graph_dfs:main",
            "graph_dfs_v2 = scout_bringup.graph_dfs_v2:main",
            "patrol = scout_bringup.patrol:main",
            "costmap_snapshot = scout_bringup.costmap_snapshot:main",
            "costmap_comparison = scout_bringup.costmap_comparison:main",
            'costmap_snapshot_v2 = scout_bringup.costmap_snapshot_v2:main',
            "costmap_comparison_v2 = scout_bringup.costmap_comparison_v2:main",
            "nav_to_pose = scout_bringup.nav_to_pose:main",
            "nav_multi_pose = scout_bringup.nav_multi_pose:main",
            'costmap_validation = scout_bringup.costmap_validation:main',
            'trigger_node = scout_bringup.trigger_node:main'
        ],
    },
)
