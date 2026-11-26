from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    sitl = LaunchConfiguration('sitl')
    time_param = {'use_sim_time': ParameterValue(sitl, value_type=bool)}
    def lesson(package, exe, **kw):
        return Node(package=package, executable=exe, output='screen', **kw)
    def include(package, name, **params):
        filename = PathJoinSubstitution([FindPackageShare(package), 'launch', name])
        return IncludeLaunchDescription(PythonLaunchDescriptionSource(filename),
                                        launch_arguments={'use_sim_time': sitl, **params}.items())
    return LaunchDescription([
        DeclareLaunchArgument('sitl', default_value='false'),
        lesson('training_sim', 'classroom', condition=UnlessCondition(sitl)),
        lesson('training_sim', 'sitl_gateway', condition=IfCondition(sitl), parameters=[time_param]),
        include('training_mapping', 'mapping.launch.py', ray_origin=PythonExpression([
            "'[0.0, 0.0, 0.10]' if '", sitl, "' == 'true' else '[0.0, 0.0, 0.25]'"])),
        include('training_planner_2d', 'plan.launch.py'),
        lesson('training_position_pid', 'path_tracker', parameters=[time_param]),
        lesson('training_flight_bridge', 'classroom_bridge', condition=UnlessCondition(sitl)),
        lesson('training_flight_bridge', 'sitl_bridge', condition=IfCondition(sitl),
               parameters=[time_param, {'transport':'gateway'}]),
    ])
