"""
| File: navigation.launch.py
| License: BSD-3-Clause
| Description: Starts Nav2 for the ROSMASTER X3 in the warehouse, so that it finds its way with the lidar. Start it with:
|
|     ros2 launch ~/PegasusSimulator/examples/ros2/navigation.launch.py [rviz:=true] [map:=my_map] [x:=0 y:=0 yaw:=0]
"""
import os
import sys
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

FOLDER = Path(__file__).resolve().parent
sys.path.append(str(FOLDER))
from warehouse_layout import LOADING_ARM, ROBOT_PLACE, seen_from_world

# A few settings of Nav2 have another name in the newer version
NEWER = {
    "bt_navigator": {"error_code_name_prefixes": ["compute_path", "follow_path", "backup", "spin", "wait"]},
    "controller_server": {"FollowPath.motion_model": "omni", "FollowPath.omni.plugin": "mppi::OmniMotionModel"}
}
JAZZY = {
    "bt_navigator": {"error_code_names": ["compute_path_error_code", "follow_path_error_code"]},
    "controller_server": {"FollowPath.motion_model": "Omni"}
}


def generate_launch_description():
    x, y, yaw = seen_from_world(LOADING_ARM, ROBOT_PLACE)
    by_version = JAZZY if os.environ.get("ROS_DISTRO") == "jazzy" else NEWER

    def start(package: str, name: str, executable: str = "", extra: dict = {}, remappings: list = []):
        return Node(
            package=package, executable=executable or name, name=name, output="screen",
            parameters=[str(FOLDER / "navigation.yaml"), {"use_sim_time": True, **by_version.get(name, {}), **extra}],
            remappings=remappings
        )

    def number(name: str):
        return ParameterValue(LaunchConfiguration(name), value_type=float)

    # The commands go from Nav2 through the velocity smoother to the robot
    commands = [("cmd_vel", "cmd_vel_nav")]
    nodes = [
        "map_server", "lidar_map_server", "amcl", "planner_server", "controller_server", "behavior_server", "bt_navigator",
        "velocity_smoother"
    ]

    return LaunchDescription([
        DeclareLaunchArgument(
            "map", default_value=str(FOLDER / "warehouse_map"),
            description="The maps of the world, without .yaml. The one for the lidar has the same name with _lidar at the end"
        ),
        DeclareLaunchArgument("x", default_value=f"{x:.3f}", description="Where the robot starts [m]"),
        DeclareLaunchArgument("y", default_value=f"{y:.3f}", description="Where the robot starts [m]"),
        DeclareLaunchArgument("yaw", default_value=f"{yaw:.4f}", description="Which way it looks [rad]"),
        DeclareLaunchArgument("rviz", default_value="false", description="Show what the robot knows in RViz"),

        start("robot_localization", "ekf_filter_node", "ekf_node"),
        start("nav2_map_server", "map_server", extra={"yaml_filename": [LaunchConfiguration("map"), ".yaml"]}),
        start("nav2_map_server", "lidar_map_server", "map_server", {"yaml_filename": [LaunchConfiguration("map"), "_lidar.yaml"]}),
        start("nav2_amcl", "amcl", extra={
            "initial_pose.x": number("x"), "initial_pose.y": number("y"), "initial_pose.z": 0.0, "initial_pose.yaw": number("yaw")
        }),
        start("nav2_planner", "planner_server"),
        start("nav2_controller", "controller_server", remappings=commands),
        start("nav2_behaviors", "behavior_server", remappings=commands),
        start("nav2_bt_navigator", "bt_navigator"),
        start("nav2_velocity_smoother", "velocity_smoother", remappings=[
            *commands, ("cmd_vel_smoothed", "mecanum_drive_controller/cmd_vel")
        ]),
        start("nav2_lifecycle_manager", "lifecycle_manager", extra={"autostart": True, "node_names": nodes, "bond_timeout": 0.0}),
        Node(
            package="rviz2", executable="rviz2", arguments=["-d", str(FOLDER / "warehouse.rviz")],
            parameters=[{"use_sim_time": True}], condition=IfCondition(LaunchConfiguration("rviz"))
        ),
    ])
