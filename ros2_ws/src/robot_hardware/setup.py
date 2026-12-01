from glob import glob

from setuptools import find_packages, setup

setup(name='robot_hardware', version='0.1.0', packages=find_packages(exclude=['test']),
      data_files=[('share/ament_index/resource_index/packages', ['resource/robot_hardware']),
                  ('share/robot_hardware', ['package.xml']),
                  ('share/robot_hardware/launch', glob('launch/*'))],
      install_requires=['setuptools'], zip_safe=True, maintainer='AGV team', maintainer_email='agv@example.invalid',
      description='Real-car base node: /cmd_vel -> Nucleo FW9, wheel odometry, IMU, safety reflex, heading hold',
      license='Apache-2.0',
      entry_points={'console_scripts': ['base_node = robot_hardware.base_node:main',
                                      'beeper_node = robot_hardware.beeper_node:main']})
