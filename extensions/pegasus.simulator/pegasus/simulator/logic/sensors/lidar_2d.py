"""
| File: lidar_2d.py
| License: BSD-3-Clause
| Description: Simulates a lidar that turns around in one plane, such as the RPLIDAR on many ground robots.
"""
__all__ = ["Lidar2D"]

import carb
import numpy as np
from omni.physx import get_physx_scene_query_interface
from scipy.spatial.transform import Rotation

from pegasus.simulator.logic.frames import find_frame, relative_pose
from pegasus.simulator.logic.sensors import Sensor
from pegasus.simulator.logic.state import State


class Lidar2D(Sensor):
    """
    A lidar that measures the distance to everything around it in one plane. The distances come from the physics engine
    and not from the graphics card. This saves graphics memory, but it means that the lidar sees the collision shapes of
    the world, and nothing that has no collision shape.
    """

    def __init__(self, config={}):
        """Initialize the Lidar2D class

        Args:
            config (dict): A Dictionary that contains all the parameters for configuring the lidar - it can be empty or only have some of the parameters used by the lidar.

        Examples:
            The dictionary default parameters are

            >>> {"frame": "laser_frame",   # The frame of the robot in which the lidar measures
            >>>  "num_rays": 720,          # Number of measurements per turn
            >>>  "min_angle": -pi,         # Angle of the first measurement [rad]
            >>>  "max_angle": pi,          # Angle of the last measurement [rad]
            >>>  "min_range": 0.2,         # It doesn't see anything closer than this, also not the robot itself [m]
            >>>  "max_range": 30.0,        # Nor anything further away [m]
            >>>  "noise": 0.01,            # Standard deviation of the measured distance [m]
            >>>  "update_rate": 10.0}      # Turns per second [Hz]
        """
        super().__init__(sensor_type="Lidar2D", update_rate=config.get("update_rate", 10.0))

        self._frame = config.get("frame", "laser_frame")
        self._min_range = config.get("min_range", 0.2)
        self._max_range = config.get("max_range", 30.0)
        self._noise = config.get("noise", 0.01)

        # The direction of each measurement in the frame of the lidar
        angles = np.linspace(config.get("min_angle", -np.pi), config.get("max_angle", np.pi), config.get("num_rays", 720))
        self._directions = np.column_stack([np.cos(angles), np.sin(angles), np.zeros(len(angles))])

        # Save the current state measured by the lidar
        self._state = {
            "frame": self._frame,
            "min_angle": angles[0],
            "max_angle": angles[-1],
            "min_range": self._min_range,
            "max_range": self._max_range,
            "scan_time": self._update_period,
            "ranges": np.full(len(angles), np.inf),
        }

    @property
    def state(self):
        """
        (dict) The 'state' of the sensor, i.e. the data produced by the sensor at any given point in time
        """
        return self._state

    def initialize(self, vehicle, origin_lat, origin_lon, origin_alt):
        """Method that finds out where on the robot the lidar is.

        Args:
            vehicle (Vehicle): A reference to the vehicle that this sensor is associated with
            origin_lat (float): The latitude of the origin of the world in degrees (might get used by some sensors).
            origin_lon (float): The longitude of the origin of the world in degrees (might get used by some sensors).
            origin_alt (float): The altitude of the origin of the world relative to sea water level (might get used by some sensors).
        """
        super().initialize(vehicle, origin_lat, origin_lon, origin_alt)
        self._position, self._rotation = relative_pose(find_frame(vehicle.root_prim, self._frame), vehicle.body_prim)

    @Sensor.update_at_rate
    def update(self, state: State, dt: float):
        """Method that measures one turn of the lidar.

        Args:
            state (State): The current state of the vehicle.
            dt (float): The time elapsed between the previous and current function calls (s).

        Returns:
            (dict) A dictionary with the measured distances, infinity where there is nothing in reach, and minus infinity
            where something is too close to be measured.
        """
        attitude = Rotation.from_quat(state.attitude)
        directions = (attitude * self._rotation).apply(self._directions)
        starts = state.position + attitude.apply(self._position) + self._min_range * directions

        physics = get_physx_scene_query_interface()
        reach = self._max_range - self._min_range
        ranges = np.full(len(directions), np.inf)
        for i, (start, direction) in enumerate(zip(starts.tolist(), directions.tolist())):
            hit = physics.raycast_closest(carb.Float3(start), carb.Float3(direction), reach)
            if hit["hit"]:
                # A ray that starts inside of something ends right there
                ranges[i] = hit["distance"] or -np.inf

        ranges += self._min_range + self._noise * np.random.randn(len(ranges))
        self._state = {**self._state, "ranges": ranges}
        return self._state
