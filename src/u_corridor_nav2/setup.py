from glob import glob
from os.path import join
from pathlib import Path
from setuptools import setup

name = 'u_corridor_nav2'
root = Path(__file__).resolve().parents[2]
setup(
    name=name,
    version='0.1.0',
    packages=[name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + name]),
        ('share/' + name, ['package.xml']),
        (join('share', name, 'launch'), glob('launch/*.launch.py')),
        (join('share', name, 'config'), glob('config/*.yaml')),
        (join('share', name, 'behavior_trees'), glob('behavior_trees/*.xml')),
        (join('share', name, 'maps'), glob('maps/*')),
        (join('share', name, 'scripts'), glob('../../scripts/*.py')),
        (join('share', name, 'docs'), glob('../../docs/*.md')),
        (join('share', name, 'experiments'), glob('../../experiments/*.md')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='yu',
    maintainer_email='yu@todo.todo',
    description='Foxy Nav2 configuration for WheelTec corridor robot',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'record_navigation_data = u_corridor_nav2.record_navigation_data:main',
        'velocity_relay = u_corridor_nav2.velocity_relay:main',
    ]},
)
