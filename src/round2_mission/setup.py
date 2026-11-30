from glob import glob
from setuptools import find_packages, setup

package_name = 'round2_mission'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='jerry',
    maintainer_email='jerry@example.com',
    description='Round 2 mission orchestration skeleton',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'mission_manager = round2_mission.mission_manager:main',
    ]},
)
