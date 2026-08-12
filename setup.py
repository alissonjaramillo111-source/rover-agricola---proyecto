import os
from glob import glob
from setuptools import setup

package_name = 'rover_agricola'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*')),
        (os.path.join('share', package_name, 'config'), glob('config/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Whis',
    maintainer_email='whis@example.com',
    description='Proyecto 3 - El Recolector Agricola (Robotica EID1080)',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'simulator_node = rover_agricola.simulator_node:main',
            'odometry_node = rover_agricola.odometry_node:main',
            'obstacle_avoider = rover_agricola.obstacle_avoider:main',
        ],
    },
)
