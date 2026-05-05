from setuptools import setup, find_packages
import os
from glob import glob

package_name = 'mpc_nav_proj'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
         glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'waypoints'),
         glob('waypoints/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='user',
    maintainer_email='user@example.com',
    description='MPC trajectory tracker with obstacle avoidance',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'mpc_controller = mpc_nav_proj.mpc_controller:main',
            'path_smoother = mpc_nav_proj.path_smoother:main',
            'obstacle_avoidance = mpc_nav_proj.obstacle_avoidance:main',
            'dynamic_obstacle_spawner = mpc_nav_proj.dynamic_obstacle_spawner:main',
        ],
    },
)
