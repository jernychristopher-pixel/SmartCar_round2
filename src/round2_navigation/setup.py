from glob import glob
from setuptools import find_packages, setup

package_name = 'round2_navigation'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml') + glob('config/*.rviz')),
        ('share/' + package_name + '/maps',
         glob('maps/*.md') + glob('maps/*.pgm') + glob('maps/*.yaml')
         + glob('maps/*.png') + glob('maps/*.json')),
        ('share/' + package_name + '/urdf', glob('urdf/*.xacro')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Jerry',
    maintainer_email='jerry@example.com',
    description='Round-two navigation interfaces and velocity adapter.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={'console_scripts': [
        'cmd_vel_adapter = round2_navigation.cmd_vel_adapter:main',
        'dense_mapper = round2_navigation.dense_mapper:main',
        'nav_route_client = round2_navigation.nav_route_client:main',
    ]},
)
