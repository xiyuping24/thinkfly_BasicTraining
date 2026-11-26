from glob import glob
from setuptools import setup

package_name = 'training_planner_2d'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/maps', glob('maps/*')),
    ],
    install_requires=['setuptools'],
    tests_require=['pytest'],
    maintainer='Thinkfly Studio',
    maintainer_email='training@example.org',
    description='Load a saved occupancy grid and plan a 2-D path.',
    license='Proprietary',
    entry_points={'console_scripts': [
        'static_planner = training_planner_2d.static_planner:main',
    ]},
)
