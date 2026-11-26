from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("transport", default_value="mavros", choices=["mavros", "gateway"]),
        Node(package="training_flight_bridge", executable="sitl_bridge", output="screen",
             parameters=[{"use_sim_time": True, "transport": LaunchConfiguration("transport")}]),
    ])
