import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'sample_rover'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*.world')),
        (os.path.join('share', package_name, 'config'), glob('config/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='jithin',
    maintainer_email='jithin@todo.todo',
    description='Sample rover simulation for Gazebo + depth-camera mapping/planning (ROS 2 Jazzy)',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'gesture_control = sample_rover.gesture_control_node:main',
            'serial_bridge = sample_rover.serial_bridge_node:main',
        ],
    },
)
