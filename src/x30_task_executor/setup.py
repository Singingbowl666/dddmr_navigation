from glob import glob
from setuptools import setup

setup(name='x30_task_executor', version='0.1.0',
      packages=['x30_task_executor'],
      data_files=[('share/ament_index/resource_index/packages', ['resource/x30_task_executor']),
                  ('share/x30_task_executor', ['package.xml']),
                  ('share/x30_task_executor/launch', glob('launch/*.py')),
                  ('share/x30_task_executor/config', glob('config/*.yaml'))],
      install_requires=['setuptools'], zip_safe=True,
      maintainer='X30', maintainer_email='ysc@localhost.local',
      description='Sequential task executor with ground projection', license='Proprietary',
      entry_points={'console_scripts': ['task_executor = x30_task_executor.node:main',
                                       'navigation_control = x30_task_executor.navigation_control:main']})
