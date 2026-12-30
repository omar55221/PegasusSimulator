"""
| File: warehouse_layout.py
| License: BSD-3-Clause
| Description: Where everything stands in the warehouse. The simulation (14_warehouse_team.py) builds it like this, and the
| mission (warehouse_mission.py) relies on it. Positions are in meters and angles in radians, in the frame of the world.
"""
import numpy as np

# The arms stand on low tables: x, y and the direction in which the robot parks
LOADING_ARM = (-4.0, 0.0, 0.0)
UNLOADING_ARM = (4.0, 3.0, np.pi)
TABLE_HEIGHT = 0.20
TABLE_SIZE = [0.50, 0.60]
TABLE_CENTER = [-0.19, 0.0]  # seen from the arm

# The frame of the base of the arm is this far above the table
ARM_BASE_HEIGHT = 0.03

# The parcels, and their places on a table, seen from the arm. They are on the side that the arm reaches best
PARCEL_SIZE = 0.03
PARCEL_PLACES = [(0.0, 0.20), (-0.14, 0.14), (-0.20, 0.0)]

# The robot parks next to the arm: x, y and heading, seen from the arm. It stops a bit further away first
ROBOT_PLACE = (0.19, -0.015, -np.pi / 2)
ROBOT_STOP = (0.90, -0.015, -np.pi / 2)

# The tray on the robot: the middle of its floor (its height is above the ground), and the places for the parcels along it,
# seen from the robot
TRAY_FLOOR = (-0.015, 0.0, 0.2735)
TRAY_PLACES = [-0.05, 0.0, 0.05]

# The height of the lidar of the robot above the floor
LIDAR_HEIGHT = 0.1475

# Where the drone starts and lands, and how high above the floor it flies
DRONE_PAD = (-6.0, -1.5)
FLIGHT_HEIGHT = 2.5


def seen_from_world(origin, place) -> tuple:
    """Convert a place (x, y, angle) that is seen from another place to the frame of the world."""
    x, y, angle = origin
    return (
        x + np.cos(angle) * place[0] - np.sin(angle) * place[1],
        y + np.sin(angle) * place[0] + np.cos(angle) * place[1],
        (angle + place[2] + np.pi) % (2 * np.pi) - np.pi
    )


def seen_from(origin, place) -> tuple:
    """Convert a place (x, y, angle) in the frame of the world to what it is seen from another place."""
    dx, dy = place[0] - origin[0], place[1] - origin[1]
    cos, sin = np.cos(origin[2]), np.sin(origin[2])
    return cos * dx + sin * dy, -sin * dx + cos * dy, (place[2] - origin[2] + np.pi) % (2 * np.pi) - np.pi
