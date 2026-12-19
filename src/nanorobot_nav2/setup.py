from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'nanorobot_nav2'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='amr',
    maintainer_email='amr@local.dev',
    description='Konfigurasi Nav2, jembatan QoS odom, watchdog cmd_vel, dan multi-waypoint NanoRobot',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'odom_cmd_safety_bridge = nanorobot_nav2.odom_cmd_safety_bridge:main',
        ],
    },
)
