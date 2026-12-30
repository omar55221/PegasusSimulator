"""
| File: ros2_robot_backend.py
| License: BSD-3-Clause
| Description: What the ROS 2 backends of the ground robots and the robotic arms have in common.
"""
__all__ = ["ROS2RobotBackend"]

# Make sure the ROS2 extension is enabled
from isaacsim.core.utils.extensions import enable_extension
enable_extension("isaacsim.ros2.bridge")

# ROS2 imports
import rclpy
from builtin_interfaces.msg import Time
from rclpy.executors import SingleThreadedExecutor, TimeoutException
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState

from isaacsim.core.simulation_manager import SimulationManager
from pegasus.simulator.logic.backends.backend import Backend
from pegasus.simulator.logic.backends.tools.ros2_camera import publish_camera


class ROS2RobotBackend(Backend):
    """
    Connects a robot to ROS 2. The topics and actions get the names that other ROS 2 software expects, so it needs no
    changes to work with the simulated robot. All the messages carry the time of the simulation, which is published on
    /clock, so start the other ROS 2 nodes with the parameter use_sim_time set to true.
    """

    # How often messages are sent and received [Hz]
    RATE = 50.0

    # The clock must only be published once, so the first backend that starts does it for all of them
    _clock_owner = None

    def __init__(self, config: dict = {}):
        """
        Args:
            config (dict): The parameters of the backend. All of them have "namespace", which is put in front of the names
            of the topics. Each robot needs its own one if there are several in the simulation. Defaults to "". And they have
            "camera_frame", the frame of the images of a camera. Defaults to the name of the camera.
        """
        super().__init__(config)
        self._time_since_tick = 0.0
        self._cameras = {}

    def initialize(self, vehicle):
        """Method that creates the ROS 2 node, named after the robot.

        Args:
            vehicle (Vehicle): A reference to the robot that this backend is associated with
        """
        super().initialize(vehicle)

        if not rclpy.ok():
            rclpy.init()
        self.node = rclpy.create_node(vehicle.vehicle_name, namespace=self.config.get("namespace", ""))
        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self.node)

        self._clock_pub = self.node.create_publisher(Clock, "/clock", 10)
        self._joint_state_pub = self.node.create_publisher(JointState, "joint_states", 10)

    def now(self) -> float:
        """The time of the simulation [s], the same that Isaac Sim writes into the camera images."""
        return SimulationManager.get_simulation_time() + SimulationManager.get_simulation_time_origin()

    @staticmethod
    def to_stamp(time: float) -> Time:
        """Converts a time in seconds to a ROS 2 message."""
        nanoseconds = round(time * 1e9)
        return Time(sec=nanoseconds // 10**9, nanosec=nanoseconds % 10**9)

    def update(self, dt: float):
        """
        Method that is called by the simulation on every physics step. It exchanges messages at a lower rate.

        Args:
            dt (float): The time elapsed between the previous and current function calls (s).
        """
        self._time_since_tick += dt
        if self._time_since_tick < 1.0 / self.RATE - 1e-6:
            return
        self._time_since_tick = 0.0

        if ROS2RobotBackend._clock_owner is None:
            ROS2RobotBackend._clock_owner = self
        if ROS2RobotBackend._clock_owner is self:
            self._clock_pub.publish(Clock(clock=self.to_stamp(self.now())))

        self.receive()
        self.publish(self.to_stamp(self.now()))

    def receive(self):
        """Method that handles the messages that came in, without waiting for new ones."""
        for _ in range(5):
            try:
                handler, _, _ = self._executor.wait_for_ready_callbacks(timeout_sec=0)
            except TimeoutException:
                return
            handler()
            if handler.exception() is not None:
                raise handler.exception()

    def publish(self, stamp: Time):
        """Method that sends the state of the robot. The classes that inherit this one add their own messages.

        Args:
            stamp (Time): The current time of the simulation.
        """
        names, positions, velocities = self.vehicle.get_joint_states()
        message = JointState()
        message.header.stamp = stamp
        message.name = names
        message.position = positions.tolist()
        message.velocity = velocities.tolist()
        self._joint_state_pub.publish(message)

    def update_sensor(self, sensor_type: str, data):
        """Method that handles the data of the sensors. Not used by default."""
        pass

    def update_graphical_sensor(self, sensor_type: str, data):
        """Method that publishes the images of a camera. It is only needed once, then Isaac Sim continues by itself.

        Args:
            sensor_type (str): A name that describes the type of sensor
            data (dict): A dictionary that contains the data produced by the sensor
        """
        if sensor_type == "MonocularCamera" and data["camera_name"] not in self._cameras:
            self._cameras[data["camera_name"]] = publish_camera(
                data, self.config.get("namespace", ""), self.config.get("camera_frame", data["camera_name"])
            )

    def update_state(self, state):
        """Method that handles the state of the vehicle. Not used by default."""
        pass

    def input_reference(self):
        """Method that returns the command for the robot. The classes that inherit this one say what it contains."""
        return []

    def start(self):
        """Method that is called when the simulation starts."""
        self._time_since_tick = 0.0

    def stop(self):
        """Method that is called when the simulation stops."""
        if ROS2RobotBackend._clock_owner is self:
            ROS2RobotBackend._clock_owner = None

    def reset(self):
        """Method that is called when the simulation is reset."""
        pass
