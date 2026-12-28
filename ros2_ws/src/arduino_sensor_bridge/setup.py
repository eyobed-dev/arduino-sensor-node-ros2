from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'arduino_sensor_bridge'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='The team',
    maintainer_email='xnuriey00@fit.vutbr.cz',
    description='The greatest ROBa project of 2026.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'bridge_node = arduino_sensor_bridge.bridge_node:main',
        ],
    },
)
