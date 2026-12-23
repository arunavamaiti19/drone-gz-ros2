from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'drone'

# Install models/ keeping its folder layout, so model://parrot_bebop_2 works.
# models/thumbnails holds preview pictures only, so it is skipped.
model_data_files = [
    (os.path.join('share', package_name, folder),
     [os.path.join(folder, name) for name in files])
    for folder, _, files in os.walk('models')
    if files and not folder.startswith(os.path.join('models', 'thumbnails'))
]

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'parameters'), glob('parameters/*.yaml')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*.sdf')),
    ] + model_data_files,

    entry_points={
        'console_scripts': [
            'controller_node = drone.controller_node:main',
            'teleop = drone.teleop:main',
            'waypoint_controller = drone.waypoint_controller:main',
            'plotter = drone.plotter:main',
        ],
    },

    install_requires=['setuptools', 'numpy'],
    extras_require={'test': ['pytest']},  # lets 'colcon test' find the tests
    zip_safe=True,
    maintainer='arunava-maiti',
    maintainer_email='arunavamaiti19@email.com',
    description='Drone simulation package',
    license='Apache-2.0',
)
