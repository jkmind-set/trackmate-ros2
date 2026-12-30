from glob import glob
from setuptools import setup

package_name = 'trackmate_arm_mock'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='TrackMate Maintainers',
    maintainer_email='jkmind-set@users.noreply.github.com',
    description='Safety-lease-gated mock DOFBOT SE arm trajectory executor and parameterized chess reach/orientation/collision checker.',
    license='GPL-3.0-only',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'gated_arm_action_mock = trackmate_arm_mock.gated_arm_action_mock:main',
            'chess_reach_checker = trackmate_arm_mock.chess_reach_checker:main',
            'chess_reposition_fsm = trackmate_arm_mock.chess_reposition_fsm:main',
        ],
    },
)
