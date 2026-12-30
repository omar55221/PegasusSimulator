#!/usr/bin/env python
"""
| File: test_robots.py
| License: BSD-3-Clause
| Description: Tests the ground robot, its lidar and the arm in Isaac Sim, without a window, a graphics card and ROS 2:
| isaac_run ~/PegasusSimulator/tests/test_robots.py
"""

# Imports to start Isaac Sim from this script
from isaacsim import SimulationApp  # must come first, it makes the other Isaac Sim modules available
simulation_app = SimulationApp({"headless": True})

import sys
import unittest
from pathlib import Path

import numpy as np
import omni.timeline
from isaacsim.core.api.objects import DynamicCuboid, FixedCuboid
from isaacsim.core.api.world import World

from pegasus.simulator.logic.backends import Backend
from pegasus.simulator.logic.interface.pegasus_interface import PegasusInterface
from pegasus.simulator.logic.sensors import Lidar2D
from pegasus.simulator.logic.vehicles.ground_robots.rosmaster_x3 import RosmasterX3, RosmasterX3Config
from pegasus.simulator.logic.vehicles.robotic_arms.mycobot_280 import MyCobot280, MyCobot280Config

sys.path.append(str(Path(__file__).resolve().parent.parent / "examples" / "ros2"))
from arm_kinematics import JOINTS, reach_from_above


class Command(Backend):
    """Gives a robot the command that a test wants."""

    def __init__(self, command):
        super().__init__(None)
        self.command = command

    def input_reference(self):
        return self.command

    def update_sensor(self, sensor_type, data):
        pass

    def update_graphical_sensor(self, sensor_type, data):
        pass

    def update_state(self, state):
        pass

    def update(self, dt):
        pass

    def start(self):
        pass

    def stop(self):
        pass

    def reset(self):
        pass


class TestRobots(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        """Put a robot between two walls, and an arm with a parcel behind one of them."""
        pg = PegasusInterface()
        pg._world = World(**pg._world_settings)
        cls.world = pg.world
        cls.world.scene.add_default_ground_plane()
        for name, x in (("front", 3.0), ("back", -2.0)):
            FixedCuboid(f"/World/{name}", position=np.array([x, 0.0, 0.25]), scale=np.array([0.1, 6.0, 0.5]), size=1.0)

        cls.drive = Command(np.zeros(3))
        cls.lidar = Lidar2D({"noise": 0.0})
        config = RosmasterX3Config()
        config.sensors, config.backends = [cls.lidar], [cls.drive]
        cls.robot = RosmasterX3("/World/robot", config=config)

        cls.hold = Command({**dict.fromkeys(JOINTS, 0.0), "gripper_controller": 0.14})
        config = MyCobot280Config()
        config.backends = [cls.hold]
        cls.arm = MyCobot280("/World/arm", [5.0, 0.0, 0.03], config=config)
        cls.parcel = cls.world.scene.add(DynamicCuboid(
            "/World/parcel", name="parcel", position=np.array([5.0, 0.2, 0.016]), scale=np.full(3, 0.03), size=1.0, mass=0.05
        ))

        cls.world.reset()
        omni.timeline.get_timeline_interface().play()

    def run_for(self, seconds: float):
        for _ in range(round(seconds / self.world.get_physics_dt())):
            self.world.step(render=False)

    def setUp(self):
        self.drive.command = np.zeros(3)
        self.run_for(0.5)

    def velocity(self) -> np.ndarray:
        state = self.robot.state
        return np.array([*state.linear_body_velocity[:2], state.angular_velocity[2]])

    def test_robot_stands_still(self):
        start = self.robot.state.position.copy()
        self.run_for(2.0)
        self.assertLess(np.linalg.norm(self.robot.state.position - start), 0.001)

    def test_robot_drives_as_commanded(self):
        for command in ([0.5, 0.0, 0.0], [-0.5, 0.0, 0.0], [0.0, 0.5, 0.0], [0.0, -0.5, 0.0], [0.0, 0.0, 1.0], [0.0, 0.0, -1.0]):
            self.drive.command = np.array(command)
            self.run_for(1.0)
            np.testing.assert_allclose(self.velocity(), command, atol=0.01)

    def test_robot_stops_at_a_wall(self):
        self.drive.command = np.array([-1.0, 0.0, 0.0])
        self.run_for(4.0)
        self.assertLess(abs(self.velocity()[0]), 0.05)
        self.assertGreater(self.robot.state.position[0], -1.95)
        self.drive.command = np.array([1.0, 0.0, 0.0])
        self.run_for(2.0)

    def test_lidar_measures_the_distance(self):
        self.run_for(0.2)
        x = self.robot.state.position[0]
        ranges = self.lidar.state["ranges"]
        angles = np.linspace(-np.pi, np.pi, len(ranges))
        self.assertAlmostEqual(ranges[np.argmin(np.abs(angles))], 2.95 - x, delta=0.02)
        self.assertAlmostEqual(ranges[0], x + 1.95, delta=0.02)

    def move_arm(self, position, gripper: float, seconds: float):
        """Move the arm to a point above the floor, and the gripper to a position."""
        goal = {**dict(zip(JOINTS, reach_from_above(position))), "gripper_controller": gripper}
        start = dict(self.hold.command)
        steps = round(seconds * 50)
        for i in range(1, steps + 1):
            self.hold.command = {joint: start[joint] + (goal[joint] - start[joint]) * i / steps for joint in goal}
            self.run_for(0.02)
        self.run_for(0.3)

    def test_arm_picks_up_a_parcel(self):
        self.move_arm([0.0, 0.2, 0.08], 0.14, 2.0)
        self.move_arm([0.0, 0.2, -0.015], 0.14, 1.0)
        self.move_arm([0.0, 0.2, -0.015], -0.5, 1.0)
        self.move_arm([0.0, 0.2, 0.08], -0.5, 1.0)
        position, _ = self.parcel.get_world_pose()
        np.testing.assert_allclose(position, [5.0, 0.2, 0.11], atol=0.01)


if __name__ == "__main__":
    runner = unittest.TextTestRunner(stream=sys.stdout, verbosity=2)  # Isaac Sim marks everything on stderr as an error
    unittest.main(argv=["test_robots"], testRunner=runner, exit=False)
    simulation_app.close()
