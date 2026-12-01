from glob import glob

from setuptools import find_packages, setup

setup(name='robot_bringup', version='0.1.0', packages=find_packages(exclude=['test']),
      data_files=[('share/ament_index/resource_index/packages', ['resource/robot_bringup']),
                  ('share/robot_bringup', ['package.xml']),
                  ('share/robot_bringup/config', glob('config/*')),
                  ('share/robot_bringup/launch', glob('launch/*'))],
      install_requires=['setuptools'], zip_safe=True, maintainer='AGV team', maintainer_email='agv@example.invalid',
      description='Real-car bringup: EKF (robot_localization) config, car and replay launch files', license='Apache-2.0',
      entry_points={'console_scripts': ['replay_log = robot_bringup.replay_log:main',
                                      'game_adapter = robot_bringup.game_adapter:main']})
