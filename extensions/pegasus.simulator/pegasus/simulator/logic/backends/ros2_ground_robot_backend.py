"""
| File: ros2_ground_robot_backend.py
| License: BSD-3-Clause
| Description: Drives a ground robot with ROS 2, with everything that the ROS 2 navigation (Nav2) needs.
"""
__all__ = ["ROS2GroundRobotBackend"]

from array import array

import numpy as np
from scipy.spatial.transform import Rotation

from pegasus.simulator.logic.backends.ros2_robot_backend import ROS2RobotBackend
from pegasus.simulator.logic.frames import list_frames, relative_pose
from pegasus.simulator.logic.rotations import rot_FLU_to_FRD

# ROS2 imports
from geometry_msgs.msg import TransformStamped, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import Imu, LaserScan
from tf2_msgs.msg import TFMessage


class ROS2GroundRobotBackend(ROS2RobotBackend):
    """
    Drives the robot with the velocity that comes from ROS 2, and publishes its odometry, the data of its sensors, the
    places of the sensors on the robot and the speed of its wheels.
    """

    def __init__(self, config: dict = {}):
        """Initialize the ROS2GroundRobotBackend class

        Args:
            config (dict): A Dictionary that contains all the parameters for configuring the backend - it can be empty or only have some of the parameters.

        Examples:
            The dictionary default parameters are

            >>> {"namespace": "",              # Put in front of all the topics
            >>>  "cmd_vel_topic": "cmd_vel",   # Velocity to drive with (geometry_msgs/TwistStamped)
            >>>  "cmd_vel_timeout": 0.5,       # The robot stops if no new velocity comes in for this long [s]
            >>>  "odom_topic": "odom",         # Position since the start and velocity (nav_msgs/Odometry)
            >>>  "scan_topic": "scan",         # Data of a Lidar2D sensor (sensor_msgs/LaserScan)
            >>>  "imu_topic": "imu/data",      # Data of an IMU sensor (sensor_msgs/Imu)
            >>>  "imu_frame": "imu_link",      # The frame of the robot in which the IMU measures
            >>>  "odom_frame": "odom",         # Name of the frame where the robot started
            >>>  "pub_odom_tf": False,         # Publish the pose of the robot in that frame on /tf. Leave this to the EKF if you use one
            >>>  "pub_frames": True}           # Publish the places of the sensors on /tf_static. Turn it off if robot_state_publisher does this
        """
        super().__init__(config)
        self._command = np.zeros(3)
        self._command_time = -np.inf
        self._messages = {}
        self._start = None

    def initialize(self, vehicle):
        """Method that creates the topics.

        Args:
            vehicle (GroundRobot): A reference to the robot that this backend is associated with
        """
        super().initialize(vehicle)
        config = self.config
        self._odom_pub = self.node.create_publisher(Odometry, config.get("odom_topic", "odom"), 10)
        self._scan_pub = self.node.create_publisher(LaserScan, config.get("scan_topic", "scan"), 10)
        self._imu_pub = self.node.create_publisher(Imu, config.get("imu_topic", "imu/data"), 10)
        self._tf_pub = self.node.create_publisher(TFMessage, "tf", 100)
        self._static_tf_pub = self.node.create_publisher(
            TFMessage, "tf_static", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        )
        self.node.create_subscription(TwistStamped, config.get("cmd_vel_topic", "cmd_vel"), self._receive_command, 10)

        self._body_frame = vehicle.body_prim.GetName()

    def _publish_frames(self):
        """Publish where the fixed parts of the robot are, such as the lidar. The turning wheels are left out."""
        wheels = [joint.GetBody1Rel().GetTargets()[0] for joint in self.vehicle.wheels.values()]
        message = TFMessage()
        for prim in list_frames(self.vehicle.root_prim):
            if prim == self.vehicle.body_prim or any(prim.GetPath().HasPrefix(wheel) for wheel in wheels):
                continue
            position, rotation = relative_pose(prim, self.vehicle.body_prim)
            message.transforms.append(self._transform(self.to_stamp(0.0), self._body_frame, prim.GetName(), position, rotation))
        self._static_tf_pub.publish(message)

    @staticmethod
    def _transform(stamp, parent: str, child: str, position, rotation: Rotation) -> TransformStamped:
        transform = TransformStamped()
        transform.header.stamp = stamp
        transform.header.frame_id = parent
        transform.child_frame_id = child
        translation, orientation = transform.transform.translation, transform.transform.rotation
        translation.x, translation.y, translation.z = (float(value) for value in position)
        orientation.x, orientation.y, orientation.z, orientation.w = (float(value) for value in rotation.as_quat())
        return transform

    def _receive_command(self, message: TwistStamped):
        self._command = np.array([message.twist.linear.x, message.twist.linear.y, message.twist.angular.z])
        self._command_time = self.now()

    def input_reference(self):
        """Method that returns the velocity to drive with.

        Returns:
            np.ndarray: The velocity [forwards, to the left, turning to the left] in m/s, m/s and rad/s
        """
        if self.now() - self._command_time > self.config.get("cmd_vel_timeout", 0.5):
            return np.zeros(3)
        return self._command

    def update_sensor(self, sensor_type: str, data):
        """Method that turns the data of a sensor into a message. It is sent together with the next state of the robot.

        Args:
            sensor_type (str): A name that describes the type of sensor
            data (dict): A dictionary that contains the data produced by the sensor
        """
        stamp = self.to_stamp(self.now())

        if sensor_type == "Lidar2D":
            message = LaserScan()
            message.header.stamp = stamp
            message.header.frame_id = data["frame"]
            message.angle_min = float(data["min_angle"])
            message.angle_max = float(data["max_angle"])
            message.angle_increment = (message.angle_max - message.angle_min) / (len(data["ranges"]) - 1)
            message.scan_time = float(data["scan_time"])
            message.range_min = float(data["min_range"])
            message.range_max = float(data["max_range"])
            message.ranges = array("f", data["ranges"].astype(np.float32).tobytes())
            self._messages[self._scan_pub] = message

        elif sensor_type == "IMU":
            # Pegasus measures like PX4 does, with the axes forward-right-down. ROS 2 uses forward-left-up
            angular_velocity = rot_FLU_to_FRD.inv().apply(data["angular_velocity"])
            acceleration = rot_FLU_to_FRD.inv().apply(data["linear_acceleration"])
            message = Imu()
            message.header.stamp = stamp
            message.header.frame_id = self.config.get("imu_frame", "imu_link")
            message.orientation_covariance[0] = -1.0  # this sensor doesn't know the orientation
            rate, linear = message.angular_velocity, message.linear_acceleration
            rate.x, rate.y, rate.z = (float(value) for value in angular_velocity)
            linear.x, linear.y, linear.z = (float(value) for value in acceleration)
            message.angular_velocity_covariance = [1e-4, 0.0, 0.0, 0.0, 1e-4, 0.0, 0.0, 0.0, 1e-4]
            message.linear_acceleration_covariance = [1e-2, 0.0, 0.0, 0.0, 1e-2, 0.0, 0.0, 0.0, 1e-2]
            self._messages[self._imu_pub] = message

    def publish(self, stamp):
        """Method that sends the odometry, the speed of the wheels and the new data of the sensors.

        Args:
            stamp (Time): The current time of the simulation.
        """
        super().publish(stamp)
        state = self.vehicle.state
        yaw = Rotation.from_quat(state.attitude).as_euler("ZYX")[0]
        if self._start is None:
            self._start = (state.position.copy(), Rotation.from_euler("z", yaw))
            if self.config.get("pub_frames", True):
                self._publish_frames()

        # Where the robot is, seen from where it started
        origin, heading = self._start
        position = heading.inv().apply(state.position - origin)
        rotation = heading.inv() * Rotation.from_euler("z", yaw)

        message = Odometry()
        message.header.stamp = stamp
        message.header.frame_id = self.config.get("odom_frame", "odom")
        message.child_frame_id = self._body_frame
        message.pose.pose.position.x = float(position[0])
        message.pose.pose.position.y = float(position[1])
        orientation = message.pose.pose.orientation
        orientation.x, orientation.y, orientation.z, orientation.w = (float(value) for value in rotation.as_quat())
        message.twist.twist.linear.x = float(state.linear_body_velocity[0])
        message.twist.twist.linear.y = float(state.linear_body_velocity[1])
        message.twist.twist.angular.z = float(state.angular_velocity[2])
        message.pose.covariance = message.twist.covariance = np.diag([1e-3] * 6).ravel().tolist()
        self._odom_pub.publish(message)

        if self.config.get("pub_odom_tf", False):
            position[2] = 0.0
            self._tf_pub.publish(TFMessage(transforms=[
                self._transform(stamp, message.header.frame_id, self._body_frame, position, rotation)
            ]))

        for publisher, sensor_message in self._messages.items():
            publisher.publish(sensor_message)
        self._messages.clear()

    def start(self):
        """Method that is called when the simulation starts. The robot waits for a new command."""
        super().start()
        self._command_time = -np.inf
        self._messages.clear()
        self._start = None
