"""
| File: arm_kinematics.py
| License: BSD-3-Clause
| Description: Calculates which joint angles bring the gripper of the myCobot 280 to a place. The dimensions of the arm come
| from the robot description of Automatic Addison (https://github.com/automaticaddison/mycobot_ros2).
"""
import numpy as np

# The joints of the arm, from the base to the gripper: the position [m] and orientation (roll, pitch, yaw) [rad] of each
# joint relative to the one before. All of them turn around their own z axis
JOINTS = {
    "link1_to_link2": ([0.0, 0.0, 0.13156], [0.0, 0.0, np.pi / 2]),
    "link2_to_link3": ([0.0, 0.0, -0.001], [0.0, np.pi / 2, -np.pi / 2]),
    "link3_to_link4": ([-0.1104, 0.0, 0.0], [0.0, 0.0, 0.0]),
    "link4_to_link5": ([-0.096, 0.0, 0.06062], [0.0, 0.0, -np.pi / 2]),
    "link5_to_link6": ([0.0, -0.07318, 0.0], [np.pi / 2, -np.pi / 2, 0.0]),
    "link6_to_link6_flange": ([0.0, 0.0456, 0.0], [-np.pi / 2, 0.0, 0.0]),
}
LIMITS = np.array([2.879793] * 5 + [3.05])

# The gripper on the last joint, and the point between its fingertips, in which direction they point (y) and close (x)
GRIPPER = ([0.0, 0.0, 0.034], [1.579, 0.0, 0.0])
FINGERTIPS = ([0.0, 0.066, -0.010], [0.0, 0.0, 0.0])


def transform(position, rpy) -> np.ndarray:
    """The 4x4 matrix of a position and an orientation given as roll, pitch and yaw."""
    (cr, cp, cy), (sr, sp, sy) = np.cos(rpy), np.sin(rpy)
    matrix = np.eye(4)
    matrix[:3, :3] = [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr]
    ]
    matrix[:3, 3] = position
    return matrix


CHAIN = [transform(*joint) for joint in JOINTS.values()]
TOOL = transform(*GRIPPER) @ transform(*FINGERTIPS)


def forward(angles) -> tuple:
    """Where the point between the fingertips is, as a 4x4 matrix in the frame of the base, and how each joint moves it."""
    pose = np.eye(4)
    axes = []
    for offset, angle in zip(CHAIN, angles):
        pose = pose @ offset
        axes.append((pose[:3, 3].copy(), pose[:3, 2].copy()))
        pose = pose @ transform([0.0, 0.0, 0.0], [0.0, 0.0, angle])
    pose = pose @ TOOL

    # The first three rows are the speed of the point, the last three the speed of turning, per rad/s of each joint
    jacobian = np.array([[*np.cross(axis, pose[:3, 3] - origin), *axis] for origin, axis in axes]).T
    return pose, jacobian


def reach_from_above(position, yaw: float = 0.0) -> np.ndarray:
    """
    Find the joint angles with which the gripper reaches a point from above, with the elbow up.

    Args:
        position (list): The point between the fingertips, in the frame of the base of the arm [m].
        yaw (float): The direction in which the fingers close, 0 is along the x axis of the base [rad].

    Returns:
        np.ndarray: The joint angles [rad], or None if the arm can't get there.
    """
    # The fingers point down, and close in the direction of yaw
    closing = np.array([np.cos(yaw), np.sin(yaw), 0.0])
    pointing = np.array([0.0, 0.0, -1.0])
    rotation = np.column_stack([closing, pointing, np.cross(closing, pointing)])

    # Start with the arm bent over the point, and follow the shortest way from there (damped least squares)
    turn = np.arctan2(position[1], position[0]) - 1.25
    turn = (turn + np.pi) % (2 * np.pi) - np.pi
    angles = np.array([turn, -0.2, -1.8, 0.4, 0.0, turn - yaw])
    for _ in range(100):
        pose, jacobian = forward(angles)
        difference = rotation @ pose[:3, :3].T
        rotate = 0.5 * np.array([
            difference[2, 1] - difference[1, 2], difference[0, 2] - difference[2, 0], difference[1, 0] - difference[0, 1]
        ])
        error = np.array([*(np.asarray(position) - pose[:3, 3]), *rotate])
        if np.linalg.norm(error) < 1e-4:
            angles[5] = (angles[5] + np.pi) % (2 * np.pi) - np.pi
            return angles if np.all(np.abs(angles) < LIMITS) else None
        step = jacobian.T @ np.linalg.solve(jacobian @ jacobian.T + 1e-4 * np.eye(6), error)
        angles = angles + np.clip(step, -0.3, 0.3)
    return None
