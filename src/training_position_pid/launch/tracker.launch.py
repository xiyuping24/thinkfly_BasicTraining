from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from pathlib import Path


def generate_launch_description():
    config = Path(get_package_share_directory("training_position_pid")) / "config" / "pid.yaml"
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("height", default_value="1.2"),
        Node(package="training_position_pid", executable="path_tracker", output="screen",
             parameters=[str(config), {
                 "use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool),
                 "height": ParameterValue(LaunchConfiguration("height"), value_type=float),
             }]),
    ])
