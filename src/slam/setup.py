import os
from glob import glob
from setuptools import setup

package_name = 'slam'

setup(
    name=package_name,
    version='0.0.0',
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
    maintainer='ubuntu',
    maintainer_email='1270161395@qq.com',
    description='TODO: Package description',
    license='TODO: License declaration',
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
        ],
    },
)
