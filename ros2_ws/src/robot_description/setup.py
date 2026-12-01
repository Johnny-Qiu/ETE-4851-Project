from setuptools import setup, find_packages
from glob import glob
setup(name='robot_description',version='0.1.0',packages=find_packages(),
      data_files=[('share/ament_index/resource_index/packages',['resource/robot_description']),
                  ('share/robot_description',['package.xml']),
                  ('share/robot_description/meshes',glob('meshes/*')),
                  ('share/robot_description/urdf',glob('urdf/*')),
                  ('share/robot_description/launch',glob('launch/*.py'))],
      install_requires=['setuptools'],zip_safe=True,maintainer='AGV team',maintainer_email='agv@example.invalid',
      description='Shared-geometry AGV URDF',license='Apache-2.0',
      entry_points={'console_scripts':['generate_description = robot_description.description:main']})
