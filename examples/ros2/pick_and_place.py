#!/usr/bin/env python3
"""
| File: pick_and_place.py
| License: BSD-3-Clause
| Description: Lets the arm of 13_ros2_robotic_arm.py pick up the parcel and put it down at another place, and back again.
"""
import rclpy

from warehouse_robots import Arm, Mission, MissionError

# Two places on the floor (x, y, angle), seen from the arm. The parcel is at the first one when the simulation starts
PLACES = [(0.0, 0.2, 0.0), (0.18, 0.05, 0.0)]
PARCEL_HEIGHT = 0.015  # of the middle of the parcel


def main():
    rclpy.init()
    mission = Mission()
    arm = Arm(mission, "", (0.0, 0.0, 0.0), height=0.03)
    try:
        mission.wait_for_start("the arm", arm.is_ready)
        for start, goal in (PLACES, PLACES[::-1]):
            mission.say(f"The arm moves the parcel from {start[:2]} to {goal[:2]}")
            arm.pick_up(lambda: (start, PARCEL_HEIGHT))
            arm.put_down(goal, 0.0)
        mission.say("Done")
    except MissionError as error:
        mission.say(f"The arm stops. {error}")
    except KeyboardInterrupt:
        pass
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
