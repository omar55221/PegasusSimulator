#!/usr/bin/env python3
"""
| File: warehouse_mission.py
| License: BSD-3-Clause
| Description: The mission of the team of 14_warehouse_team.py. The loading arm puts parcels on the ground robot, the ground
| robot brings them to the unloading arm with Nav2, and the drone follows it. Then the robot and the drone go back.
| warehouse_team.launch.py starts it together with Nav2.
"""
import argparse
import sys

import numpy as np
import rclpy

from warehouse_layout import *
from warehouse_robots import Arm, Drone, GroundRobot, Mission, MissionError


def deliver(mission: Mission, count: int) -> bool:
    """The whole mission, with a number of parcels. Returns whether all of them arrived."""
    loading_arm = Arm(mission, "/loading_arm", LOADING_ARM, TABLE_HEIGHT + ARM_BASE_HEIGHT)
    unloading_arm = Arm(mission, "/unloading_arm", UNLOADING_ARM, TABLE_HEIGHT + ARM_BASE_HEIGHT)
    robot = GroundRobot(mission)
    drone = Drone(mission, robot)

    print("Waiting for the simulation and Nav2 ...", flush=True)
    mission.wait_for_start("the simulation", lambda: mission.seconds() > 0.0 and len(mission.parcels) >= count)
    mission.wait_for_start("the loading arm", loading_arm.is_ready)
    mission.wait_for_start("the unloading arm", unloading_arm.is_ready)
    mission.wait_for_start("the drone", drone.is_ready)
    mission.wait_for_start("Nav2", robot.is_ready)

    mission.say("The arms get ready")
    loading_arm.rest()
    unloading_arm.rest()

    # Load the robot. The drone takes off before the last parcel, so nobody has to wait for it
    for i in range(count):
        if i == count - 1:
            mission.say("The drone takes off")
            drone.call("takeoff")
        mission.say(f"The loading arm puts parcel {i + 1} on the robot")
        loading_arm.pick_up(lambda: mission.find_parcel(i))
        tray_place = seen_from_world(robot.place_at(LOADING_ARM), (TRAY_FLOOR[0] + TRAY_PLACES[i], TRAY_FLOOR[1], 0.0))
        loading_arm.put_down(seen_from_world(LOADING_ARM, tray_place), TRAY_FLOOR[2])
    loading_arm.rest()

    mission.wait_until(lambda: drone.state == "flying", "the drone takes off", 40.0)
    mission.say("The robot leaves, and the drone follows it")
    drone.following = True
    robot.park(LOADING_ARM, ROBOT_STOP)
    robot.navigate(seen_from_world(UNLOADING_ARM, ROBOT_STOP))
    mission.say("The robot parks at the unloading arm")
    robot.park(UNLOADING_ARM, ROBOT_PLACE)

    for i in range(count):
        mission.say(f"The unloading arm takes parcel {i + 1}")
        unloading_arm.pick_up(lambda: mission.find_parcel(i))
        unloading_arm.put_down(seen_from_world(UNLOADING_ARM, (*PARCEL_PLACES[i], 0.0)), TABLE_HEIGHT)
    unloading_arm.rest()

    mission.say("The robot and the drone go back")
    robot.park(UNLOADING_ARM, ROBOT_STOP)
    robot.navigate(seen_from_world(LOADING_ARM, ROBOT_STOP))
    robot.park(LOADING_ARM, ROBOT_PLACE)
    drone.go_home()

    # Check where the parcels are now
    delivered = 0
    for i in range(count):
        (x, y, _), height = mission.find_parcel(i)
        goal_x, goal_y, _ = seen_from_world(UNLOADING_ARM, (*PARCEL_PLACES[i], 0.0))
        delivered += bool(np.linalg.norm([x - goal_x, y - goal_y, height - TABLE_HEIGHT - PARCEL_SIZE / 2]) < 0.02)
    mission.say(f"Done: {delivered} of {count} parcels delivered")
    return delivered == count


def main():
    parser = argparse.ArgumentParser(description="Let the team in the warehouse deliver parcels")
    parser.add_argument("--parcels", type=int, default=3, choices=[1, 2, 3], help="how many parcels to deliver")
    args, _ = parser.parse_known_args()

    rclpy.init()
    mission = Mission()
    success = False
    try:
        success = deliver(mission, args.parcels)
    except MissionError as error:
        mission.say(f"The mission stops. {error}")
    except KeyboardInterrupt:
        pass
    rclpy.try_shutdown()
    sys.exit(0 if success else 1)


if __name__ == "__main__":
    main()
