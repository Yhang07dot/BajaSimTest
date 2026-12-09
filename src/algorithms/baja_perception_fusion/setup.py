from glob import glob
from setuptools import setup

package = 'baja_perception_fusion'

setup(
    name=package,
    version='0.1.0',
    packages=[package],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package]),
        ('share/' + package, ['package.xml']),
        ('share/' + package + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Baja Perception Team',
    maintainer_email='jiang270331@outlook.com',
    description='LiDAR-camera fusion perception for 3D obstacle detection and road boundary estimation',
    license='MIT',
    entry_points={
        'console_scripts': [
            'perception = baja_perception_fusion.node:main',
            'slam_2d = baja_perception_fusion.slam_node:main',
        ],
    },
)
