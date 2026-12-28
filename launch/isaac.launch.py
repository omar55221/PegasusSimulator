#!/usr/bin/env python3
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction, Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def launch_isaac_sim(context):

    def argument(name):
        return LaunchConfiguration(name).perform(context)

    # The isaac_run command comes with the Pegasus Simulator. It uses the ROS 2 libraries inside Isaac Sim, so tell it which version we run
    isaac_run = os.path.join(os.path.expanduser(argument('pegasus_simulator')), 'scripts', 'isaac_run.sh')
    options = ['--ros', os.environ['ROS_DISTRO']]
    if argument('stream').lower() == 'true':
        options.append('--stream')

    script = os.path.join(argument('config_dir'), argument('config'))

    return [ExecuteProcess(
        cmd=['bash', '-c', 'source "$0" && isaac_run "$@"', isaac_run, *options, script, argument('world')],
        output='screen',
        cwd=argument('config_dir'),
        on_exit=Shutdown())]


def generate_launch_description():

    # Get the Isaac Sim configuration file to be launched
    files_path = os.path.join(get_package_share_directory('pegasus_isaac'), 'config')

    # Launch the pegasus control and navigation code stack
    pegasus_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('pegasus'), 'launch/simulation/iris_sim.launch.py')),
        launch_arguments={
            'vehicle_id': '1',
            'vehicle_ns': 'drone',
            'connection': 'udp://:14540'
        }.items()
    )

    return LaunchDescription([
        DeclareLaunchArgument('config_dir', default_value=files_path, description='The directory where the configuration files are stored'),
        DeclareLaunchArgument('config', default_value='isaac_px4.py', description='The configuration to be launched by Isaac Sim'),
        DeclareLaunchArgument('world', default_value='Warehouse', description='The world to be launched by Isaac Sim'),
        DeclareLaunchArgument('stream', default_value='false', description='Stream the simulator instead of opening a window (for machines without a screen)'),
        DeclareLaunchArgument('pegasus_simulator', default_value='~/PegasusSimulator', description='Where the Pegasus Simulator is installed'),
        OpaqueFunction(function=launch_isaac_sim),
        pegasus_launch
    ])
