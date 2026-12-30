from setuptools import setup

package_name = 'trackmate_safety'

setup(
    name=package_name,
    version='2.3.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='TrackMate Maintainers',
    maintainer_email='jkmind-set@users.noreply.github.com',
    description='TrackMate Safety Veto & Arm Interlock supervisor (Pi 5) and mock arm node (Jetson).',
    license='GPL-3.0-only',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'safety_supervisor = trackmate_safety.safety_supervisor:main',
            'mock_arm_node = trackmate_safety.mock_arm_node:main',
        ],
    },
)
