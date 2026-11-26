from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package="training_flight_bridge", executable="sitl_bridge", output="screen",
             parameters=[{"use_sim_time": True}]),
    ])
