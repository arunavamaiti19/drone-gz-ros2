from setuptools import setup
import os
from glob import glob

package_name = 'drone'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        # Required
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name,
            ['package.xml']),

        # Launch files
        (os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py')),

        # Worlds (if you still have them)
        (os.path.join('share', package_name, 'worlds'),
            glob('worlds/*')),

        # Parameters (if you still have them)
        (os.path.join('share', package_name, 'parameters'),
            glob('parameters/*')),

        (os.path.join('share', package_name, 'models'),
    ['models/quad.xacro']),

    ],
    entry_points={
        'console_scripts': [
            'controller_node = drone.controller_node:main',
            'teleop = drone.teleop:main',
        ],
    },

    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='arunava-maiti',
    maintainer_email='arunavamaiti19@email.com',
    description='Drone simulation package',
    license='Apache-2.0',
)