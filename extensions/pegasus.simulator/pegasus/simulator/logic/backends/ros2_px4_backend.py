"""
| File: ros2_px4_backend.py
| License: BSD-3-Clause
| Description: Flies a drone with PX4 from ROS 2, with a topic for the target pose and services to take off and land.
"""
__all__ = ["ROS2PX4Backend"]

import numpy as np
from pymavlink import mavutil
from scipy.spatial.transform import Rotation

from pegasus.simulator.logic.backends.ros2_robot_backend import ROS2RobotBackend

# ROS2 imports
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from std_srvs.srv import Trigger

# The number of the offboard mode of PX4, in which it follows the target of another computer
PX4_OFFBOARD = 6


class ROS2PX4Backend(ROS2RobotBackend):
    """
    Tells PX4 where to fly. PX4 is still the autopilot, and gets its orders over MAVLink, as it would from a computer on
    board of a real drone. Add this backend after the PX4MavlinkBackend, which connects PX4 to the motors and sensors.

    The target poses are in the frame of the simulated world. PX4 only knows its own estimate of where it is and how fast
    it moves, so the difference to the reality is corrected all the time, like an indoor positioning system would do.
    """

    def __init__(self, config: dict = {}):
        """Initialize the ROS2PX4Backend class

        Args:
            config (dict): A Dictionary that contains all the parameters for configuring the backend - it can be empty or only have some of the parameters.

        Examples:
            The dictionary default parameters are

            >>> {"vehicle_id": 0,            # The same id as in the PX4MavlinkBackend
            >>>  "namespace": "drone0",      # Put in front of the names below. By default "drone" and the id
            >>>  "takeoff_height": 2.0,      # How far up it goes when it takes off [m]
            >>>  "max_speed": 1.0,           # How fast it flies to the target [m/s]
            >>>  "max_acceleration": 0.5}    # How quickly it speeds up and slows down [m/s^2]

            The topics and services are

            >>> goal_pose   # Where to fly to (geometry_msgs/PoseStamped), in the frame of the world
            >>> pose        # Where it is (geometry_msgs/PoseStamped)
            >>> state       # "on the ground", "taking off", "flying", "landing" or "released" (std_msgs/String)
            >>> takeoff     # Service that starts the motors and goes up (std_srvs/Trigger)
            >>> land        # Service that goes down and stops the motors (std_srvs/Trigger)
        """
        self._vehicle_id = config.get("vehicle_id", 0)
        super().__init__({"namespace": f"drone{self._vehicle_id}", **config})
        self._px4 = None
        self._forget()

    def _forget(self):
        """Start again without knowing anything about PX4."""
        self._state = "on the ground"
        self._connected = False
        self._armed = False
        self._offboard = False
        self._offset = None             # real position and velocity minus the estimate of PX4
        self._setpoint = np.zeros(3)    # the point that PX4 follows on its way to the goal, and its velocity
        self._velocity = np.zeros(3)
        self._goal = np.zeros(3)
        self._yaw = 0.0
        self._state_since = 0.0
        self._last_command = -np.inf
        self._last_heartbeat = -np.inf

    def initialize(self, vehicle):
        """Method that creates the topics and services.

        Args:
            vehicle (Vehicle): A reference to the drone that this backend is associated with
        """
        super().initialize(vehicle)
        self._pose_pub = self.node.create_publisher(PoseStamped, "pose", 10)
        self._state_pub = self.node.create_publisher(String, "state", 10)
        self.node.create_subscription(PoseStamped, "goal_pose", self._receive_goal, 10)
        self.node.create_service(Trigger, "takeoff", self._take_off)
        self.node.create_service(Trigger, "land", self._land)

    # ------------------------------
    # Orders from ROS 2
    # ------------------------------

    def _change_state(self, state: str):
        self._state = state
        self._state_since = self.now()
        self._last_command = -np.inf
        self.node.get_logger().info(f"The drone is {state}")

    def _receive_goal(self, message: PoseStamped):
        if self._state not in ("taking off", "flying"):
            self.node.get_logger().warning("The drone ignores the goal, because it isn't flying", throttle_duration_sec=5.0)
            return
        position, q = message.pose.position, message.pose.orientation
        self._goal = np.array([position.x, position.y, position.z])
        self._yaw = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_euler("ZYX")[0]

    def _take_off(self, request, response):
        if self._state in ("taking off", "flying", "landing"):
            response.message = f"The drone is already {self._state}"
        elif self._offset is None:
            response.message = "PX4 is still starting. Try again in a few seconds"
        else:
            position = self.vehicle.state.position
            self._yaw = Rotation.from_quat(self.vehicle.state.attitude).as_euler("ZYX")[0]
            self._setpoint = position.copy()
            self._velocity = np.zeros(3)
            self._goal = position + [0.0, 0.0, 0.0 if self._armed else self.config.get("takeoff_height", 2.0)]
            self._change_state("taking off")
            response.success = True
        return response

    def _land(self, request, response):
        if self._state in ("taking off", "flying"):
            self._change_state("landing")
            response.success = True
        else:
            response.message = f"The drone is {self._state}"
        return response

    # ------------------------------
    # MAVLink
    # ------------------------------

    def _listen(self):
        """Read what PX4 says about itself."""
        while (message := self._px4.recv_match(blocking=False)) is not None:
            kind = message.get_type()
            if kind == "HEARTBEAT" and message.autopilot == mavutil.mavlink.MAV_AUTOPILOT_PX4:
                self._connected = True
                self._armed = bool(message.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                self._offboard = (message.custom_mode >> 16) & 0xFF == PX4_OFFBOARD
            elif kind == "LOCAL_POSITION_NED":
                state = self.vehicle.state
                estimate = [message.y, message.x, -message.z, message.vy, message.vx, -message.vz]
                offset = np.concatenate([state.position, state.linear_velocity]) - estimate
                self._offset = offset if self._offset is None else self._offset + 0.05 * (offset - self._offset)
            elif kind == "STATUSTEXT" and message.severity <= mavutil.mavlink.MAV_SEVERITY_WARNING:
                self.node.get_logger().warning(f"PX4: {message.text}")

    def _command(self, command: int, *parameters):
        self._px4.mav.command_long_send(1, 1, command, 0, *parameters, *[0.0] * (7 - len(parameters)))

    def _send_setpoint(self, goal):
        """Move the setpoint a bit closer to the goal, and send it."""
        distance = goal - self._setpoint
        length = np.linalg.norm(distance)
        limit = self.config.get("max_acceleration", 0.5)
        speed = min(self.config.get("max_speed", 1.0), np.sqrt(2.0 * limit * length), length * self.RATE)
        acceleration = (distance / max(length, 1e-6) * speed - self._velocity) * self.RATE
        acceleration *= min(1.0, limit / max(np.linalg.norm(acceleration), 1e-6))
        self._velocity = self._velocity + acceleration / self.RATE
        self._setpoint = self._setpoint + self._velocity / self.RATE

        # From the world (east, north, up) to the estimate of PX4 (north, east, down)
        x, y, z = self._setpoint - self._offset[:3]
        vx, vy, vz = self._velocity - self._offset[3:]
        ax, ay, az = acceleration
        yaw = (np.pi / 2 - self._yaw + np.pi) % (2 * np.pi) - np.pi
        self._px4.mav.set_position_target_local_ned_send(
            0, 1, 1, mavutil.mavlink.MAV_FRAME_LOCAL_NED, mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE,
            y, x, -z, vy, vx, -vz, ay, ax, -az, yaw, 0.0
        )

    def publish(self, stamp):
        """Method that sends the pose of the drone, and guides PX4.

        Args:
            stamp (Time): The current time of the simulation.
        """
        state = self.vehicle.state
        message = PoseStamped()
        message.header.stamp = stamp
        message.header.frame_id = "map"
        position, orientation = message.pose.position, message.pose.orientation
        position.x, position.y, position.z = (float(value) for value in state.position)
        orientation.x, orientation.y, orientation.z, orientation.w = (float(value) for value in state.attitude)
        self._pose_pub.publish(message)
        self._state_pub.publish(String(data=self._state))

        self._listen()
        if not self._connected:
            return

        if self.now() - self._last_heartbeat >= 1.0:
            self._last_heartbeat = self.now()
            self._px4.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_ONBOARD_CONTROLLER, mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)

        time = self.now() - self._state_since
        ask_again = self.now() - self._last_command >= 0.5
        if self._state == "taking off":
            if self._offboard and self._armed:
                # The motors need a moment, so the setpoint doesn't run ahead of the drone
                goal = self._goal.copy()
                goal[2] = min(goal[2], state.position[2] + 1.0)
                self._send_setpoint(goal)
                if abs(state.position[2] - self._goal[2]) < 0.2:
                    self._change_state("flying")
            else:
                self._send_setpoint(self._setpoint)
                if time > 20.0:
                    self.node.get_logger().error("PX4 refuses to take off")
                    self._change_state("on the ground")
                elif time > 1.0 and ask_again:
                    # PX4 only accepts these when it already gets setpoints
                    self._last_command = self.now()
                    self._command(mavutil.mavlink.MAV_CMD_DO_SET_MODE, mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, PX4_OFFBOARD)
                    self._command(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1.0)

        elif self._state == "flying":
            self._send_setpoint(self._goal)
            if not self._armed or not self._offboard:
                self.node.get_logger().warning("PX4 changed its mode, so someone else controls the drone now")
                self._change_state("released" if self._armed else "on the ground")

        elif self._state == "landing":
            if not self._armed:
                self._change_state("on the ground")
            elif ask_again:
                self._last_command = self.now()
                self._command(mavutil.mavlink.MAV_CMD_NAV_LAND)

        elif self._state == "released" and not self._armed:
            self._change_state("on the ground")

    def start(self):
        """Method that is called when the simulation starts. It opens the connection on which PX4 talks to other computers."""
        super().start()
        self._forget()
        if self._px4 is None:
            self._px4 = mavutil.mavlink_connection(f"udpin:127.0.0.1:{14540 + self._vehicle_id}", source_system=1, source_component=191)

    def stop(self):
        """Method that is called when the simulation stops. It closes the connection."""
        super().stop()
        if self._px4 is not None:
            self._px4.close()
            self._px4 = None
