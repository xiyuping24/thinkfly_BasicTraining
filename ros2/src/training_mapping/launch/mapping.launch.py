from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    defaults = {
        'use_sim_time': 'false', 'odom_topic': '/Odometry', 'cloud_topic': '/cloud_registered_body',
        'odom_frame': 'camera_init', 'body_frame': 'body', 'map_frame': 'map',
        'ground_z': '-0.15', 'ray_origin': '[0.0, 0.0, 0.0]', 'sync_slop': '0.035',
        'max_age': '0.75', 'stride': '1',
    }
    params = {key: LaunchConfiguration(key) for key in
              ('odom_frame', 'body_frame', 'map_frame', 'ray_origin')}
    for name, kind in [('ground_z', float), ('sync_slop', float), ('max_age', float),
                       ('use_sim_time', bool), ('stride', int)]:
        params[name] = ParameterValue(LaunchConfiguration(name), value_type=kind)
    return LaunchDescription([
        *[DeclareLaunchArgument(key, default_value=value) for key, value in defaults.items()],
        Node(package='training_mapping', executable='lidar_mapper', output='screen',
             parameters=[params], remappings=[
                 ('/Odometry', LaunchConfiguration('odom_topic')),
                 ('/cloud_registered_body', LaunchConfiguration('cloud_topic')),
             ]),
    ])
