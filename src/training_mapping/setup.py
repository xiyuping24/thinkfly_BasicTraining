from glob import glob
from setuptools import setup

package_name = 'training_mapping'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    tests_require=['pytest'],
    maintainer='Thinkfly Studio',
    maintainer_email='training@example.org',
    description='Build and save a 2-D occupancy grid from FAST-LIO body clouds.',
    license='Proprietary',
    entry_points={'console_scripts': [
        'lidar_mapper = training_mapping.lidar_mapper:main',
        'save_map = training_mapping.save_map:main',
    ]},
)
