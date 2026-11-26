from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    fixture = PathJoinSubstitution([FindPackageShare('training_planner_2d'), 'maps', 'classroom.yaml'])
    args = {
        'map_file': (fixture, str), 'map_frame': ('map', str), 'use_sim_time': ('false', bool),
        'start_x': ('0.0', float), 'start_y': ('0.0', float), 'goal_x': ('3.0', float),
        'goal_y': ('0.0', float), 'inflation_m': ('0.4', float),
    }
    return LaunchDescription([
        *[DeclareLaunchArgument(name, default_value=value) for name, (value, _) in args.items()],
        Node(package='training_planner_2d', executable='static_planner', output='screen',
             parameters=[{name: ParameterValue(LaunchConfiguration(name), value_type=kind)
                          for name, (_, kind) in args.items()}]),
    ])
