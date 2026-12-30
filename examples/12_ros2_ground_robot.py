#!/usr/bin/env python
"""
| File: 12_ros2_ground_robot.py
| License: BSD-3-Clause
| Description: A ground robot with mecanum wheels, a lidar and a camera that is driven with ROS 2. Drive it with the
| keyboard: ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true -r cmd_vel:=/mecanum_drive_controller/cmd_vel
"""

# Imports to start Isaac Sim from this script
from isaacsim import SimulationApp  # must come first, it makes the other Isaac Sim modules available
import argparse

parser = argparse.ArgumentParser(description="A ground robot that is driven with ROS 2")
parser.add_argument("--headless", action="store_true", help="run without a window")
args, _ = parser.parse_known_args()

# Start Isaac Sim's simulation environment
# Note: this simulation app must be instantiated right after the SimulationApp import, otherwise the simulator will crash
# as this is the object that will load all the extensions and load the actual simulator.
simulation_app = SimulationApp({"headless": args.headless})

# -----------------------------------
# The actual script should start here
# -----------------------------------
import numpy as np
import omni.timeline
from isaacsim.core.api.objects import FixedCuboid
from isaacsim.core.api.world import World

# Import the Pegasus API
from pegasus.simulator.params import SIMULATION_ENVIRONMENTS
from pegasus.simulator.logic.backends import ROS2GroundRobotBackend
from pegasus.simulator.logic.interface.pegasus_interface import PegasusInterface
from pegasus.simulator.logic.vehicles.ground_robots.rosmaster_x3 import RosmasterX3, RosmasterX3Config


class GroundRobotApp:
    """
    A ground robot in a room with some boxes.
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
        self.pg.load_environment(SIMULATION_ENVIRONMENTS["Curved Gridroom"])

        # Something for the lidar to see
        for i, (x, y) in enumerate([(2.0, 0.0), (0.0, 1.5), (-1.5, -1.0), (1.0, -2.0)]):
            FixedCuboid(f"/World/box{i}", position=np.array([x, y, 0.2]), size=0.4, color=np.array([0.8, 0.4, 0.1]))

        # Create the robot. Its topics have the same names as in the Gazebo simulation of Automatic Addison. With pub_odom_tf,
        # RViz shows how it moves. Leave that out if something else publishes it, such as navigation.launch.py
        config = RosmasterX3Config()
        config.camera = True
        config.backends = [ROS2GroundRobotBackend({
            "cmd_vel_topic": "mecanum_drive_controller/cmd_vel",
            "odom_topic": "mecanum_drive_controller/odom",
            "camera_frame": "cam_1_depth_optical_frame",
            "pub_odom_tf": True
        })]
        RosmasterX3("/World/rosmaster_x3", config=config)

        # Reset the simulation environment so that all articulations (aka robots) are initialized
        self.world.reset()

        # Look at the robot from above
        self.pg.set_viewport_camera([-1.5, -1.5, 1.2], [0.0, 0.0, 0.1])

    def run(self):
        """
        Method that implements the application main loop, where the physics steps are executed.
        """

        # Start the simulation
        self.timeline.play()

        # The "infinite" loop
        while simulation_app.is_running():

            # Update the UI of the app and perform the physics step
            self.world.step(render=True)

        # Cleanup and stop
        self.timeline.stop()
        simulation_app.close()


def main():

    # Instantiate the app
    app = GroundRobotApp()

    # Run the application loop
    app.run()


if __name__ == "__main__":
    main()
