from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('prefix', default_value='/tmp/training_map'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        Node(package='training_mapping', executable='save_map', output='screen', parameters=[{
            'prefix': ParameterValue(LaunchConfiguration('prefix'), value_type=str),
            'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
        }]),
    ])
