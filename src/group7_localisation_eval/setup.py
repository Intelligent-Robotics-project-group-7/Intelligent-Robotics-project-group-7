"""ZH: 安装独立评估程序。 EN: Install isolated evaluation programs."""
from setuptools import find_packages, setup
from glob import glob
setup(name='group7_localisation_eval', version='0.1.0', packages=find_packages(),
      data_files=[('share/ament_index/resource_index/packages', ['resource/group7_localisation_eval']),
                  ('share/group7_localisation_eval', ['package.xml']),
                  ('share/group7_localisation_eval/launch', glob('launch/*.py'))],
      install_requires=['setuptools'], zip_safe=True,
      maintainer='Group 7', maintainer_email='lucas@example.invalid',
      description='Closed-loop localisation evaluation / 闭环定位评估', license='Apache-2.0',
      entry_points={'console_scripts': [
          'eval_logger = group7_localisation_eval.logger:main',
          'fixed_waypoints = group7_localisation_eval.waypoints:main',
          'pf_authority = group7_localisation_eval.pf_authority:main',
          'evaluate_trials = group7_localisation_eval.scoring:main',
      ]})
