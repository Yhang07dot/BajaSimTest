from glob import glob
from setuptools import setup

package = 'baja_demo_slam'
setup(name=package, version='0.1.0', packages=[package],
      data_files=[('share/ament_index/resource_index/packages', ['resource/'+package]),
                  ('share/'+package, ['package.xml']),
                  ('share/'+package+'/launch', glob('launch/*.launch.py')),
                  ('share/'+package+'/config', glob('config/*'))],
      install_requires=['setuptools', 'numpy'], zip_safe=True,
      maintainer='Baja algorithm team', maintainer_email='maintainer@example.com',
      description='Independent wheel/lidar SLAM demo', license='MIT',
      entry_points={'console_scripts': ['inputs = baja_demo_slam.node:main',
                                       'initial_pose = baja_demo_slam.initial_pose:main']})
