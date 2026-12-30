"""
| File: test_warehouse.py
| License: BSD-3-Clause
| Description: Tests the calculations behind the warehouse mission. They need neither Isaac Sim nor ROS 2:
| python3 ~/PegasusSimulator/tests/test_warehouse.py
"""
import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.append(str(Path(__file__).resolve().parent.parent / "examples" / "ros2"))
from arm_kinematics import LIMITS, forward, reach_from_above
from lidar_docking import find_table
from warehouse_layout import *


class TestArm(unittest.TestCase):

    def test_gripper_gets_to_the_point_from_above(self):
        for position in ([0.2, 0.0, 0.1], [0.0, 0.2, 0.0], [-0.14, 0.14, 0.05]):
            for yaw in (-0.5, 0.0, 0.5):
                pose, _ = forward(reach_from_above(position, yaw))
                np.testing.assert_allclose(pose[:3, 3], position, atol=1e-3)
                np.testing.assert_allclose(pose[:3, 1], [0.0, 0.0, -1.0], atol=1e-3)  # the fingers point down
                np.testing.assert_allclose(pose[:2, 0], [np.cos(yaw), np.sin(yaw)], atol=1e-3)  # and close along yaw

    def test_says_when_a_point_is_too_far_away(self):
        self.assertIsNone(reach_from_above([0.5, 0.0, 0.1]))

    def test_reaches_all_places_with_room_for_errors(self):
        table = PARCEL_SIZE / 2 - ARM_BASE_HEIGHT
        tray = TRAY_FLOOR[2] + PARCEL_SIZE / 2 - TABLE_HEIGHT - ARM_BASE_HEIGHT
        places = [(*place, table) for place in PARCEL_PLACES]
        for place in TRAY_PLACES:
            x, y, _ = seen_from_world(ROBOT_PLACE, (TRAY_FLOOR[0] + place, TRAY_FLOOR[1], 0.0))
            places.append((x, y, tray))
        for x, y, z in places:
            for dx, dy in ((0.0, 0.0), (0.02, 0.0), (-0.02, 0.0), (0.0, 0.02), (0.0, -0.02)):
                for height in (z, 0.11):
                    angles = reach_from_above([x + dx, y + dy, height])
                    self.assertIsNotNone(angles, f"{x + dx:.2f}, {y + dy:.2f}, {height:.2f}")
                    self.assertTrue(np.all(np.abs(angles) < LIMITS))


class TestDocking(unittest.TestCase):

    def scan(self, robot: tuple, rng) -> np.ndarray:
        """What a lidar at a place in front of a table sees of it. The front of the table is at x = 0."""
        width, depth = TABLE_SIZE[1], TABLE_SIZE[0]
        angles = np.linspace(-np.pi, np.pi, 720)
        cos, sin = np.cos(angles + robot[2]), np.sin(angles + robot[2])
        x = np.sort([(-depth - robot[0]) / cos, -robot[0] / cos], axis=0)
        y = np.sort([(-width / 2 - robot[1]) / sin, (width / 2 - robot[1]) / sin], axis=0)
        near, far = np.maximum(x[0], y[0]), np.minimum(x[1], y[1])
        distances = np.where((near < far) & (near > 0.0), near, 5.0) + 0.01 * rng.standard_normal(len(angles))
        points = np.column_stack([distances * np.cos(angles), distances * np.sin(angles)])
        return points[distances > 0.2]

    def test_finds_the_table(self):
        rng = np.random.default_rng(0)
        for distance in (0.13, 0.4, 0.84):
            for _ in range(50):
                robot = (distance, rng.uniform(-0.1, 0.1), -np.pi / 2 + rng.uniform(-0.2, 0.2))
                x, y, angle = seen_from(robot, (0.0, 0.0, 0.0))
                guess = (x + rng.uniform(-0.07, 0.07), y + rng.uniform(-0.07, 0.07), angle + rng.uniform(-0.2, 0.2))
                dx, dy, turn = seen_from((x, y, angle), find_table(self.scan(robot, rng), guess, TABLE_SIZE[1]))
                self.assertLess(abs(dx), 0.01)
                self.assertLess(abs(dy), 0.03)
                self.assertLess(abs(turn), 0.03)

    def test_says_when_there_is_no_table(self):
        points = np.random.default_rng(0).uniform(-5.0, 5.0, (720, 2))
        self.assertIsNone(find_table(points, (0.5, 0.0, 0.0), TABLE_SIZE[1]))


class TestLayout(unittest.TestCase):

    def test_there_and_back_again(self):
        place = (1.0, -2.0, 0.7)
        np.testing.assert_allclose(seen_from(UNLOADING_ARM, seen_from_world(UNLOADING_ARM, place)), place, atol=1e-9)


if __name__ == "__main__":
    unittest.main()
