"""
| File: lidar_docking.py
| License: BSD-3-Clause
| Description: Measures where a table stands in front of a robot, from what its lidar sees. This is more precise than the
| position on the map, which can be off by several centimeters.
"""
import numpy as np

from warehouse_layout import seen_from, seen_from_world


def find_table(points: np.ndarray, guess: tuple, width: float) -> tuple:
    """
    Find the straight front of a table in the points that a lidar sees.

    Args:
        points (np.ndarray): The points in the frame of the robot, one per row [m].
        guess (tuple): Roughly where the table is: the middle of its front and the direction in which the front looks
            (x, y, angle), also in the frame of the robot. At most 10 cm and 0.3 rad off.
        width (float): How wide the table is [m].

    Returns:
        tuple: Precisely where the table is, in the same form as the guess, or None if the lidar doesn't see all of it.
    """
    # Look closer to the front each time, so that nothing else counts in the end
    for distance in (0.15, 0.06, 0.04):
        x, y, _ = seen_from(guess, (points[:, 0], points[:, 1], 0.0))
        front = (np.abs(x) < distance) & (np.abs(y) < width / 2 + distance)
        if np.count_nonzero(front) < 20:
            return None

        # The straight line through the points, and the middle between its two ends
        slope, offset = np.polyfit(y[front], x[front], 1)
        first, last = np.min(y[front]), np.max(y[front])
        middle = (first + last) / 2
        guess = seen_from_world(guess, (offset + slope * middle, middle, -np.arctan(slope)))

    return guess if abs(last - first - width) < 0.05 else None
