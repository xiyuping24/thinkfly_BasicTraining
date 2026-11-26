"""Start ROS 2 MAVROS for a local PX4 Classic SITL instance."""
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction, Shutdown
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from training_flight_bridge.bridge import local_sitl_url, sitl_fcu_url


def start(context):
    url = LaunchConfiguration('fcu_url').perform(context)
    if not url:
        url = sitl_fcu_url(LaunchConfiguration('px4_root').perform(context))
    if not local_sitl_url(url):
        raise ValueError(f'Expected local PX4 SITL UDP ports, got {url!r}')
    mavros = get_package_share_path('mavros')
    return [
        LogInfo(msg=f'PX4 SITL MAVROS link {url}'),
        # All composited nodes (UAS, router and plugins) must use Gazebo time.
        # Leave the process node name unset to preserve their individual names.
        Node(package='mavros', executable='mavros_node', output='screen',
             parameters=[str(mavros / 'launch' / 'px4_config.yaml'), {
                 'use_sim_time': True,
                 'plugin_allowlist': ['sys_status', 'sys_time', 'imu', 'command',
                                      'local_position', 'setpoint_velocity'],
                 'fcu_url': url,
             }], on_exit=Shutdown(reason='MAVROS exited')),
        Node(package='training_flight_bridge', executable='sitl_bridge', output='screen',
             condition=IfCondition(LaunchConfiguration('flight')),
             parameters=[{'use_sim_time': True}],
             on_exit=Shutdown(reason='PX4 flight bridge exited')),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('px4_root', default_value=os.getenv('PX4_ROOT', str(Path.home() / 'PX4_Firmware'))),
        DeclareLaunchArgument('fcu_url', default_value=os.getenv('TRAINING_FCU_URL', ''),
                              description='Local MAVLink UDP URL; auto-detect from PX4 if empty.'),
        DeclareLaunchArgument('flight', default_value='false', choices=['true', 'false']),
        OpaqueFunction(function=start),
    ])
