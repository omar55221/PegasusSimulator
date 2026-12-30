#!/usr/bin/env python
"""
| File: 13_ros2_robotic_arm.py
| License: BSD-3-Clause
| Description: A robotic arm with a gripper that is moved with ROS 2. Let it pick up the parcel in front of it:
| python3 ~/PegasusSimulator/examples/ros2/pick_and_place.py. Its controllers have the names that MoveIt expects.
"""

# Imports to start Isaac Sim from this script
from isaacsim import SimulationApp  # must come first, it makes the other Isaac Sim modules available
import argparse

parser = argparse.ArgumentParser(description="A robotic arm that is moved with ROS 2")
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
from isaacsim.core.api.objects import DynamicCuboid
from isaacsim.core.api.world import World

# Import the Pegasus API
from pegasus.simulator.params import SIMULATION_ENVIRONMENTS
from pegasus.simulator.logic.interface.pegasus_interface import PegasusInterface
from pegasus.simulator.logic.vehicles.robotic_arms.mycobot_280 import MyCobot280


class RoboticArmApp:
    """
    A robotic arm on the floor, with a small parcel next to it.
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

        # Create the arm. Its base is at the origin of the world, on the floor
        MyCobot280("/World/mycobot_280")

        # Add a parcel of 3 cm and 50 g
        self.world.scene.add(DynamicCuboid(
            "/World/parcel", name="parcel", position=np.array([0.0, 0.2, 0.016]), scale=np.full(3, 0.03), size=1.0, mass=0.05,
            color=np.array([0.9, 0.2, 0.1])
        ))

        # Reset the simulation environment so that all articulations (aka robots) are initialized
        self.world.reset()

        # Look at the arm from the side
        self.pg.set_viewport_camera([0.7, 0.7, 0.5], [0.0, 0.0, 0.15])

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
    app = RoboticArmApp()

    # Run the application loop
    app.run()


if __name__ == "__main__":
    main()
