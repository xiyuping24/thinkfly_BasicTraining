"""Start Gazebo Classic and one instance of PX4 SITL with the classroom Mid360."""
import atexit
import os
from pathlib import Path
import tempfile

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, Shutdown
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from training_gazebo.world import compose_world


def start(context):
    px4 = Path(LaunchConfiguration('px4_root').perform(context)).expanduser().resolve()
    build = px4 / 'build/px4_sitl_default'
    executable = build / 'bin/px4'
    plugins = build / 'build_gazebo'
    models = px4 / 'Tools/sitl_gazebo/models'
    for required in (executable, build / 'etc/init.d-posix/rcS',
                     plugins / 'libgazebo_mavlink_interface.so', models / 'iris/iris.sdf'):
        if not required.is_file():
            raise RuntimeError(f'Missing {required}. Build PX4 v1.13.2 with '
                               'DONT_RUN=1 make px4_sitl_default gazebo, then set px4_root.')
    share = Path(get_package_share_directory('training_gazebo'))
    # Each run gets a fresh PX4 parameter store. Clean up after children have exited.
    runtime = tempfile.TemporaryDirectory(prefix='thinkfly-px4-')
    atexit.register(runtime.cleanup)
    world_file = Path(runtime.name) / 'classroom.world'
    compose_world(px4, share, world_file)

    def prepend(name, *paths):
        return os.pathsep.join([*map(str, paths), *filter(None, [context.environment.get(name)])])

    sim_env = {
        'GAZEBO_MODEL_PATH': prepend('GAZEBO_MODEL_PATH', models),
        'GAZEBO_PLUGIN_PATH': prepend(
            'GAZEBO_PLUGIN_PATH', Path(get_package_prefix('training_gazebo')) / 'lib',
            Path(get_package_prefix('gazebo_plugins')) / 'lib',
            Path(get_package_prefix('gazebo_ros')) / 'lib', plugins),
        'LD_LIBRARY_PATH': prepend('LD_LIBRARY_PATH', plugins),
        'GAZEBO_MODEL_DATABASE_URI': '',
    }
    server = ExecuteProcess(
        cmd=['gzserver', '--verbose', str(world_file), '-s', 'libgazebo_ros_init.so',
             '--ros-args', '--params-file', str(share / 'config/clock.yaml'), '--'],
        additional_env=sim_env, output='screen',
        on_exit=Shutdown(reason='Gazebo server exited'))
    sitl = ExecuteProcess(
        cmd=[str(executable), str(build / 'etc'), '-s', 'etc/init.d-posix/rcS', '-d'],
        cwd=runtime.name,
        additional_env={'PX4_SIM_MODEL': 'iris', 'PX4_ESTIMATOR': 'ekf2'},
        output='screen', on_exit=Shutdown(reason='PX4 SITL exited'))
    gui = ExecuteProcess(cmd=['gzclient'], condition=IfCondition(LaunchConfiguration('gui')),
                         additional_env=sim_env, output='screen')
    gate = Node(package='training_gazebo', executable='imu_stability_gate.py',
                parameters=[{'use_sim_time': True}], output='screen',
                on_exit=Shutdown(reason='IMU stability gate exited'))
    return [server, sitl, gui, gate]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('px4_root', default_value=os.environ.get(
            'PX4_ROOT', str(Path.home() / 'PX4_Firmware'))),
        DeclareLaunchArgument('gui', default_value='false',
                              description='Show the Gazebo Classic client'),
        OpaqueFunction(function=start),
    ])
