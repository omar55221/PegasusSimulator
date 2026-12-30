#!/usr/bin/env python
"""
| File: 14_warehouse_team.py
| License: BSD-3-Clause
| Description: A team of robots in a warehouse: an arm loads parcels onto a ground robot, the ground robot brings them to a
| second arm, which unloads them, and a drone with PX4 follows the ground robot. This file only simulates them. Another
| program gives the orders over ROS 2: ros2 launch ~/PegasusSimulator/examples/ros2/warehouse_team.launch.py
"""

# Imports to start Isaac Sim from this script
from isaacsim import SimulationApp  # must come first, it makes the other Isaac Sim modules available
import argparse

parser = argparse.ArgumentParser(description="A drone, a ground robot and two arms in a warehouse")
parser.add_argument("--world", default="Warehouse with Shelves", help="the environment, for example 'Warehouse' to save graphics memory")
parser.add_argument("--headless", action="store_true", help="run without a window")
parser.add_argument("--save-maps", metavar="NAME", help="write the maps of the environment for Nav2, such as NAME.yaml, and quit")
args, _ = parser.parse_known_args()

# Start Isaac Sim's simulation environment
# Note: this simulation app must be instantiated right after the SimulationApp import, otherwise the simulator will crash
# as this is the object that will load all the extensions and load the actual simulator.
simulation_app = SimulationApp({"headless": args.headless})

# -----------------------------------
# The actual script should start here
# -----------------------------------
import os
import sys

import numpy as np
import omni.timeline
from isaacsim.core.api.materials import PhysicsMaterial
from isaacsim.core.api.objects import DynamicCuboid, FixedCuboid, VisualCylinder
from isaacsim.core.api.world import World
from scipy.spatial.transform import Rotation

# Import the Pegasus API
from pegasus.simulator.params import ROBOTS, SIMULATION_ENVIRONMENTS
from pegasus.simulator.logic.backends import PX4MavlinkBackend, PX4MavlinkBackendConfig, ROS2PX4Backend, ROS2RoboticArmBackend
from pegasus.simulator.logic.interface.pegasus_interface import PegasusInterface
from pegasus.simulator.logic.occupancy_map import save_occupancy_map
from pegasus.simulator.logic.vehicles.ground_robots.rosmaster_x3 import RosmasterX3, RosmasterX3Config
from pegasus.simulator.logic.vehicles.multirotor import Multirotor, MultirotorConfig
from pegasus.simulator.logic.vehicles.robotic_arms.mycobot_280 import MyCobot280, MyCobot280Config

# ROS 2, to tell the arms where the parcels are
import rclpy
from geometry_msgs.msg import Pose, PoseArray

# Where everything stands
sys.path.append(os.path.dirname(os.path.realpath(__file__)) + "/ros2")
from warehouse_layout import *


class WarehouseTeamApp:
    """
    A drone, a ground robot and two arms in one warehouse.
    """

    def __init__(self):
        """
        Method that initializes the app and is used to set up the simulation environment.
        """

        # Acquire the timeline that will be used to start/stop the simulation
        self.timeline = omni.timeline.get_timeline_interface()

        # Start the Pegasus Interface and the world
        self.pg = PegasusInterface()
        self.pg._world = World(**self.pg._world_settings)
        self.world = self.pg.world
        self.pg.load_asset(SIMULATION_ENVIRONMENTS[args.world], "/World/layout")

        self.add_station("loading_arm", LOADING_ARM)
        self.add_station("unloading_arm", UNLOADING_ARM)
        self.add_parcels()
        self.add_ground_robot()
        self.add_drone()

        # Reset the simulation environment so that all articulations (aka robots) are initialized
        self.world.reset()

        # Look at the loading arm from above
        self.pg.set_viewport_camera([LOADING_ARM[0] + 1.6, LOADING_ARM[1] - 1.8, 1.5], [LOADING_ARM[0], LOADING_ARM[1], 0.3])

    def add_station(self, name: str, place: tuple):
        """Add a table with an arm. The topics and actions of the arm start with its name."""
        x, y, _ = seen_from_world(place, (*TABLE_CENTER, 0.0))
        FixedCuboid(
            f"/World/{name}_table", position=np.array([x, y, TABLE_HEIGHT / 2]), scale=np.array([*TABLE_SIZE, TABLE_HEIGHT]),
            size=1.0, color=np.array([0.35, 0.25, 0.15])
        )
        config = MyCobot280Config()
        config.backends = [ROS2RoboticArmBackend({"namespace": name})]
        MyCobot280(
            f"/World/{name}", [place[0], place[1], TABLE_HEIGHT + ARM_BASE_HEIGHT],
            Rotation.from_euler("z", place[2]).as_quat(), config=config
        )

    def add_parcels(self):
        """Put the parcels next to the loading arm."""
        cardboard = PhysicsMaterial("/World/cardboard", static_friction=0.6, dynamic_friction=0.5, restitution=0.0)
        self.parcels = []
        for i, (color, place) in enumerate(zip(([0.9, 0.2, 0.1], [0.1, 0.4, 0.9], [0.95, 0.75, 0.1]), PARCEL_PLACES)):
            x, y, angle = seen_from_world(LOADING_ARM, (*place, 0.0))
            self.parcels.append(self.world.scene.add(DynamicCuboid(
                f"/World/parcel{i}", name=f"parcel{i}", position=np.array([x, y, TABLE_HEIGHT + PARCEL_SIZE / 2 + 0.001]),
                scale=np.full(3, PARCEL_SIZE), size=1.0, mass=0.05, color=np.array(color), physics_material=cardboard
            )))

        # A real arm would find the parcels with a camera. Here the simulation publishes where they are
        self.node = rclpy.create_node("parcel_camera")
        self.parcel_pub = self.node.create_publisher(PoseArray, "parcels", 10)
        self.world.add_physics_callback("parcels", self.publish_parcels)
        self.time_since_parcels = 0.0

    def publish_parcels(self, dt: float):
        self.time_since_parcels += dt
        if self.time_since_parcels < 0.1:
            return
        self.time_since_parcels = 0.0
        message = PoseArray()
        message.header.frame_id = "map"
        for parcel in self.parcels:
            position, (w, x, y, z) = parcel.get_world_pose()
            pose = Pose()
            pose.position.x, pose.position.y, pose.position.z = (float(value) for value in position)
            pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = float(x), float(y), float(z), float(w)
            message.poses.append(pose)
        self.parcel_pub.publish(message)

    def add_ground_robot(self):
        """Park the ground robot next to the loading arm."""
        config = RosmasterX3Config()
        config.tray = True
        x, y, heading = seen_from_world(LOADING_ARM, ROBOT_PLACE)
        RosmasterX3("/World/rosmaster_x3", [x, y, config.wheel_radius], Rotation.from_euler("z", heading).as_quat(), config=config)

    def add_drone(self):
        """Put the drone on its pad."""
        VisualCylinder(
            "/World/drone_pad", position=np.array([*DRONE_PAD, 0.002]), radius=0.4, height=0.004, color=np.array([0.1, 0.5, 0.2])
        )
        config = MultirotorConfig()
        config.backends = [
            PX4MavlinkBackend(PX4MavlinkBackendConfig({
                "vehicle_id": 0,
                "px4_autolaunch": True,
                "px4_dir": self.pg.px4_path,
                "px4_vehicle_model": self.pg.px4_default_airframe
            })),
            ROS2PX4Backend({"vehicle_id": 0, "takeoff_height": FLIGHT_HEIGHT})
        ]
        Multirotor("/World/drone0", ROBOTS["Iris"], 0, [*DRONE_PAD, 0.07], config=config)

    def save_maps(self, name: str):
        """Save one map to plan the way, and one to find the robot with the lidar. The lidar looks under some shelves."""
        save_occupancy_map(name + ".yaml", height=(0.1, FLIGHT_HEIGHT + 0.3))  # there must be room for the drone, too
        save_occupancy_map(name + "_lidar.yaml", height=(LIDAR_HEIGHT - 0.005, LIDAR_HEIGHT + 0.005), resolution=0.025)

    def run(self):
        """
        Method that implements the application main loop, where the physics steps are executed.
        """

        # Start the simulation
        self.timeline.play()

        if args.save_maps:
            self.world.step(render=False)
            self.save_maps(args.save_maps)

        # The "infinite" loop
        while simulation_app.is_running() and not args.save_maps:

            # Update the UI of the app and perform the physics step
            self.world.step(render=True)

        # Cleanup and stop. The update lets the drone stop PX4
        self.timeline.stop()
        simulation_app.update()
        simulation_app.close()


def main():

    # Instantiate the app
    app = WarehouseTeamApp()

    # Run the application loop
    app.run()


if __name__ == "__main__":
    main()
