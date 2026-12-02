"""ZH: 安装启动文件和就绪检查工具。 EN: Install launch files and readiness tools."""
from glob import glob
from setuptools import find_packages, setup

setup(
    name='group7_bringup', version='0.1.0', packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/group7_bringup']),
        ('share/group7_bringup', ['package.xml']),
        ('share/group7_bringup/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'], zip_safe=True,
    maintainer='Group 7', maintainer_email='group7@example.invalid',
    description='Staged TurtleBot4 search-and-rescue bringup', license='Apache-2.0',
    entry_points={'console_scripts': [
        'wait_ready = group7_bringup.wait_ready:main',
        'docker_vision = group7_bringup.docker_vision:main',
    ]},
)
