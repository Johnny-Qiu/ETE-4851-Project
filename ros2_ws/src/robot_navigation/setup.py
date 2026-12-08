from setuptools import setup, find_packages
from glob import glob
setup(name='robot_navigation',version='0.1.0',packages=find_packages(),
      data_files=[('share/ament_index/resource_index/packages',['resource/robot_navigation']),
                  ('share/robot_navigation',['package.xml']),
                  ('share/robot_navigation/config',glob('config/*')),
                  ('share/robot_navigation/launch',glob('launch/*.py'))],
      install_requires=['setuptools'],zip_safe=True,maintainer='AGV team',maintainer_email='agv@example.invalid',
      description='AGV CoppeliaSim bridge and untuned Lyrical Nav2 bringup',license='Apache-2.0',
      entry_points={'console_scripts':['coppelia_bridge = robot_navigation.bridge:main',
                                      'render_nav2 = robot_navigation.parameters:main',
                                      'event_runner = robot_navigation.event_node:main',
                                      'goal_follower = robot_navigation.goal_follower:main',
                                      'race_runner = robot_navigation.race_node:main',
                                      'simulation_game_inputs = robot_navigation.sim_game_inputs:main']})
