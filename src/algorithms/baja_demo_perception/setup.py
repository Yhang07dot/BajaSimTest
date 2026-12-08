from glob import glob
from setuptools import setup

package = 'baja_demo_perception'
setup(name=package, version='0.1.0', packages=[package],
      data_files=[('share/ament_index/resource_index/packages', ['resource/' + package]),
                  ('share/' + package, ['package.xml']),
                  ('share/' + package + '/launch', glob('launch/*.launch.py'))],
      install_requires=['setuptools', 'numpy', 'scipy'], zip_safe=True,
      maintainer='Baja algorithm team', maintainer_email='maintainer@example.com',
      description='Sensor-only geometric perception demo', license='MIT',
      entry_points={'console_scripts': ['perception = baja_demo_perception.node:main']})
