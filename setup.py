from setuptools import setup
import os
from glob import glob

package_name = 'comp4034_cwk'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name, f'{package_name}.utils'],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # Install launch files
        (os.path.join('share', package_name, 'launch'), 
            glob('launch/*.py')),
        # Install config files
        (os.path.join('share', package_name, 'config'), 
            glob('config/*.yaml')),
        # Install rviz config
        (os.path.join('share', package_name, 'rviz'), 
            glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='COMP4034 Student',
    maintainer_email='student@nottingham.ac.uk',
    description='COMP4034 Autonomous Mobile Robotics Coursework - Treasure Hunt',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'perception_node = comp4034_cwk.perception_node:main',
            'explorer_node = comp4034_cwk.explorer_node:main',
            'marker_publisher = comp4034_cwk.marker_publisher:main',
        ],
    },
)
