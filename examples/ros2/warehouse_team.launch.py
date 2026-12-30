"""
| File: warehouse_team.launch.py
| License: BSD-3-Clause
| Description: Starts Nav2 and the mission for the team of 14_warehouse_team.py. Start the simulation first, and then:
|
|     ros2 launch ~/PegasusSimulator/examples/ros2/warehouse_team.launch.py [parcels:=3] [rviz:=true]
"""
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

FOLDER = Path(__file__).resolve().parent


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("parcels", default_value="3", description="How many parcels to deliver (1 to 3)"),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(FOLDER / "navigation.launch.py"))),
        ExecuteProcess(
            cmd=["python3", str(FOLDER / "warehouse_mission.py"), "--parcels", LaunchConfiguration("parcels")],
            name="mission", output="screen", on_exit=Shutdown(reason="The mission is over")
        ),
    ])
