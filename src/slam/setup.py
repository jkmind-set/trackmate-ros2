import os
from glob import glob
from setuptools import setup

package_name = 'slam'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob(os.path.join('launch', '*.*'))),
        (os.path.join('share', package_name, 'launch/include'), glob(os.path.join('launch/include', '*.*'))),
        (os.path.join('share', package_name, 'config'), glob(os.path.join('config', '*.*'))),
        (os.path.join('share', package_name, 'rviz'), glob(os.path.join('rviz', '*.*'))),
        (os.path.join('share', package_name, 'maps'), [f for f in glob(os.path.join('maps', '*.*')) if os.path.isfile(f)]),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='TrackMate Maintainers',
    maintainer_email='jkmind-set@users.noreply.github.com',
    description='TrackMate 2D/3D SLAM, frozen-map Nav2 house navigation, HTTP companion API, and safety guards.',
    license='GPL-3.0-only',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'map_save = slam.map_save:main',
            'frontier_explorer = slam.frontier_explorer:main',
            'go_to_room = slam.go_to_room:main',
            'trackmate_api = slam.trackmate_api:main',
            'cmd_vel_watchdog = slam.cmd_vel_watchdog:main',
            'rumi_cmd_vel_guard = slam.rumi_cmd_vel_guard:main',
            'rumi_room_nav_guard = slam.rumi_room_nav_guard:main',
            'wifi_heatmap_logger = slam.wifi_heatmap_logger:main',
            'wifi_heatmap_plot = slam.wifi_heatmap_plot:main',
        ],
    },
)
