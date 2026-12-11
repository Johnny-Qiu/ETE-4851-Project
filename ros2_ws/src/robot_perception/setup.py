from glob import glob

from setuptools import find_packages, setup

setup(name='robot_perception', version='0.1.0', packages=find_packages(exclude=['test']),
      data_files=[('share/ament_index/resource_index/packages', ['resource/robot_perception']),
                  ('share/robot_perception', ['package.xml']),
                  ('share/robot_perception/launch', glob('launch/*'))],
      install_requires=['setuptools'], zip_safe=True, maintainer='AGV team', maintainer_email='agv@example.invalid',
      description='LiDAR tracking (Events 3/4) + camera lane detector (Event 2)', license='Apache-2.0',
      entry_points={'console_scripts': ['tracker_node = robot_perception.tracker_node:main',
                                      'lane_node = robot_perception.lane_node:main',
                                      'opponent_detector_node = robot_perception.opponent_detector_node:main',
                                      'scan_filter_node = robot_perception.scan_filter_node:main']})
