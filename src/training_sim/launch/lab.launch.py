from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def include(package, launch_file, **arguments):
    path = PathJoinSubstitution([FindPackageShare(package), 'launch', launch_file])
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(path),
                                    launch_arguments=arguments.items())


def generate_launch_description():
    px4 = LaunchConfiguration('px4_root')
    return LaunchDescription([
        DeclareLaunchArgument('px4_root', default_value=EnvironmentVariable(
            'PX4_ROOT', default_value=PathJoinSubstitution([EnvironmentVariable('HOME'), 'PX4_Firmware']))),
        DeclareLaunchArgument('gui', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('flight', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('fcu_url', default_value=''),
        include('training_gazebo', 'classroom.launch.py', px4_root=px4, gui=LaunchConfiguration('gui')),
        include('training_fast_lio', 'fast_lio.launch.py', use_sim_time='true'),
        include('training_mapping', 'mapping.launch.py', use_sim_time='true', ray_origin='[0.0, 0.0, 0.10]'),
        include('training_planner_2d', 'plan.launch.py', use_sim_time='true'),
        include('training_position_pid', 'tracker.launch.py', use_sim_time='true'),
        include('training_flight_bridge', 'native_mavros.launch.py', px4_root=px4,
                fcu_url=LaunchConfiguration('fcu_url'), flight=LaunchConfiguration('flight')),
    ])
