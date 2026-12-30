"""
| File: warehouse_robots.py
| License: BSD-3-Clause
| Description: Gives orders to the robots of 14_warehouse_team.py over ROS 2, such as "carry this parcel" or "drive there".
| The order in which things happen is in warehouse_mission.py.
"""
import time

import numpy as np
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory, ParallelGripperCommand
from geometry_msgs.msg import PoseArray, PoseStamped, TwistStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
from sensor_msgs.msg import JointState, LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from trajectory_msgs.msg import JointTrajectoryPoint

from arm_kinematics import JOINTS, reach_from_above
from lidar_docking import find_table
from warehouse_layout import *

GRIPPER_OPEN = 0.14
GRIPPER_CLOSED = -0.5


class MissionError(Exception):
    """Something didn't work, so the mission can't go on."""


class Mission(Node):
    """
    The part that all the robots share: it waits until something has happened while messages come in. All times are in
    seconds of the simulation, which can be slower or faster than real ones.
    """

    def __init__(self):
        super().__init__("warehouse_mission", parameter_overrides=[Parameter("use_sim_time", value=True)])
        self._messages = SingleThreadedExecutor()
        self._messages.add_node(self)
        self.parcels = []
        self.create_subscription(PoseArray, "/parcels", self._receive_parcels, 10)

    def _receive_parcels(self, message: PoseArray):
        self.parcels = message.poses

    def seconds(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def say(self, text: str):
        print(f"[{self.seconds():6.1f} s] {text}", flush=True)

    def wait_until(self, condition, what: str, timeout: float):
        """Wait until a condition is true."""
        start, last_time, last_change = self.seconds(), None, time.monotonic()
        while not condition():
            self._messages.spin_once(timeout_sec=0.05)
            now = self.seconds()
            if now != last_time:
                last_time, last_change = now, time.monotonic()
            if now - start > timeout:
                raise MissionError(f"Waited {timeout:.0f} s for this: {what}")
            if time.monotonic() - last_change > 60.0:
                raise MissionError("The simulation stands still")

    def wait(self, seconds: float):
        end = self.seconds() + seconds
        self.wait_until(lambda: self.seconds() >= end, "the time passes", seconds + 5.0)

    def wait_for_start(self, name: str, is_ready):
        """Wait until a part of the simulation or of Nav2 has started. This doesn't need the time of the simulation."""
        start = time.monotonic()
        while not is_ready():
            self._messages.spin_once(timeout_sec=0.1)
            if time.monotonic() - start > 180.0:
                raise MissionError(f"There is no sign of {name}")
        self.say(f"Found {name}")

    def run_action(self, client: ActionClient, goal, what: str, timeout: float):
        """Send a goal to an action, and wait for the result."""
        future = client.send_goal_async(goal)
        self.wait_until(future.done, f"an answer about this: {what}", 10.0)
        if not future.result().accepted:
            raise MissionError(f"This was refused: {what}")
        future = future.result().get_result_async()
        self.wait_until(future.done, what, timeout)
        if future.result().status != GoalStatus.STATUS_SUCCEEDED:
            raise MissionError(f"This failed: {what}")
        return future.result().result

    def find_parcel(self, parcel: int) -> tuple:
        """Where a parcel is now: its place (x, y, angle), and the height of its middle above the floor."""
        position, q = self.parcels[parcel].position, self.parcels[parcel].orientation
        angle = np.arctan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y ** 2 + q.z ** 2))
        return (position.x, position.y, angle), position.z


class Arm:
    """An arm that can pick up parcels and put them down. All places are given as (x, y, angle) in the frame of the world."""

    def __init__(self, mission: Mission, namespace: str, place: tuple, height: float):
        """
        Args:
            mission (Mission): The node that sends the orders.
            namespace (str): What the names of the topics and actions of the arm start with, such as "/loading_arm".
            place (tuple): Where the base of the arm stands.
            height (float): How high the frame of the base is above the floor [m].
        """
        self.mission = mission
        self.name = namespace.strip("/").replace("_", " ") or "arm"
        self.place = place
        self.height = height
        self.safe_height = height + 0.11  # high enough to pass over parcels and the tray
        self.angles = None
        self.arm = ActionClient(mission, FollowJointTrajectory, f"{namespace}/arm_controller/follow_joint_trajectory")
        self.gripper = ActionClient(mission, ParallelGripperCommand, f"{namespace}/gripper_action_controller/gripper_cmd")
        mission.create_subscription(JointState, f"{namespace}/joint_states", self._receive_joint_states, 10)

    def _receive_joint_states(self, message: JointState):
        angles = dict(zip(message.name, message.position))
        self.angles = np.array([angles[joint] for joint in JOINTS])

    def is_ready(self) -> bool:
        return self.angles is not None and self.arm.server_is_ready() and self.gripper.server_is_ready()

    def pick_up(self, find):
        """
        Pick up a parcel.

        Args:
            find: A function that tells where the parcel is now: its place, and the height of its middle above the floor [m].
        """
        self.grip(GRIPPER_OPEN)
        self.move_above(find()[0])
        place, height = find()  # look again, now that the arm is above it
        self.move_straight(place, self.safe_height, height)
        if not self.grip(GRIPPER_CLOSED):
            raise MissionError(f"The {self.name} missed the parcel")
        self.move_straight(place, height, self.safe_height)

    def put_down(self, place: tuple, floor: float):
        """Put the parcel down at a place whose floor has this height [m]."""
        height = floor + PARCEL_SIZE / 2 + 0.003  # let go just above the floor
        self.move_above(place)
        self.move_straight(place, self.safe_height, height)
        self.grip(GRIPPER_OPEN)
        self.move_straight(place, height, self.safe_height)

    def rest(self):
        """Hold the gripper over the table, out of the way of the robot."""
        self.move_above(seen_from_world(self.place, (-0.12, 0.0, 0.0)))

    def move_above(self, place: tuple):
        """Move the gripper to a point high above a place, on a curve."""
        angles = self.reach(place, self.safe_height)
        speed = 1.2  # of the fastest joint [rad/s]
        self.follow([self.angles, angles], max(1.5 * np.max(np.abs(angles - self.angles)) / speed, 0.5))

    def move_straight(self, place: tuple, start: float, end: float):
        """Move the gripper straight up or down, between two heights above a place."""
        steps = np.linspace(0.0, 1.0, 9)
        heights = start + (end - start) * steps ** 2 * (3.0 - 2.0 * steps)  # starts and stops gently
        self.follow([self.reach(place, height) for height in heights], 1.2)

    def reach(self, place: tuple, height: float) -> np.ndarray:
        """The joint angles with which the gripper is at a height above a place."""
        x, y, yaw = seen_from(self.place, place)
        yaw = (yaw + np.pi / 4) % (np.pi / 2) - np.pi / 4  # a parcel looks the same from four sides
        angles = reach_from_above([x, y, height - self.height], yaw)
        if angles is None:
            raise MissionError(f"The {self.name} can't reach a place at {x:.2f}, {y:.2f} m")
        return angles

    def follow(self, path: list, duration: float):
        """Move the joints along a path, whose points have the same time between them. The arm is at the first one already."""
        step = duration / (len(path) - 1)
        speeds = np.gradient(np.array(path), step, axis=0)
        speeds[-1] = 0.0
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(JOINTS)
        for i in range(1, len(path)):
            goal.trajectory.points.append(JointTrajectoryPoint(
                positions=path[i].tolist(), velocities=speeds[i].tolist(), time_from_start=Duration(seconds=i * step).to_msg()
            ))
        self.mission.run_action(self.arm, goal, f"the {self.name} moves", duration + 5.0)

    def grip(self, position: float) -> bool:
        """Open or close the gripper. Returns whether it holds something."""
        goal = ParallelGripperCommand.Goal()
        goal.command.name = ["gripper_controller"]
        goal.command.position = [position]
        return self.mission.run_action(self.gripper, goal, f"the gripper of the {self.name} moves", 5.0).stalled


class GroundRobot:
    """The robot that carries the parcels."""

    def __init__(self, mission: Mission):
        self.mission = mission
        self.scan = None
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, mission)
        self.navigation = ActionClient(mission, NavigateToPose, "/navigate_to_pose")
        self.velocity = mission.create_publisher(TwistStamped, "/mecanum_drive_controller/cmd_vel", 10)
        mission.create_subscription(LaserScan, "/scan", self._receive_scan, 10)

    def _receive_scan(self, message: LaserScan):
        self.scan = message

    def is_ready(self) -> bool:
        return self.navigation.server_is_ready() and self.scan is not None and self.place() is not None

    def _find_frame(self, frame: str, origin: str) -> tuple:
        """The place (x, y, angle) of a frame, seen from another one."""
        transform = self.buffer.lookup_transform(origin, frame, Time()).transform
        return transform.translation.x, transform.translation.y, 2.0 * np.arctan2(transform.rotation.z, transform.rotation.w)

    def place(self) -> tuple:
        """Where the robot is on the map (x, y, heading), or None if Nav2 doesn't know it yet."""
        try:
            return self._find_frame("base_footprint", "map")
        except TransformException:
            return None

    def place_at(self, arm: tuple) -> tuple:
        """Where the robot is, seen from an arm (x, y, heading). The lidar measures this with the table of the arm."""
        distances = np.array(self.scan.ranges)
        angles = self.scan.angle_min + self.scan.angle_increment * np.arange(len(distances))
        seen = np.isfinite(distances)
        lidar = self._find_frame(self.scan.header.frame_id, "base_footprint")
        x, y, _ = seen_from_world(lidar, (distances[seen] * np.cos(angles[seen]), distances[seen] * np.sin(angles[seen]), 0.0))

        # The map says roughly where the front of the table should be
        front = (TABLE_CENTER[0] + TABLE_SIZE[0] / 2, TABLE_CENTER[1], 0.0)
        guess = seen_from(self.place(), seen_from_world(arm, front))
        table = find_table(np.column_stack([x, y]), guess, TABLE_SIZE[1])
        if table is None:
            raise MissionError("The robot doesn't see the table of the arm")
        return seen_from_world(front, seen_from(table, (0.0, 0.0, 0.0)))

    def navigate(self, place: tuple):
        """Drive to a place (x, y, heading) with Nav2, around everything that is in the way."""
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.pose.position.x, goal.pose.pose.position.y = float(place[0]), float(place[1])
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = float(np.sin(place[2] / 2)), float(np.cos(place[2] / 2))
        for tries_left in (2, 1, 0):
            try:
                self.mission.run_action(self.navigation, goal, "the robot drives", 240.0)
                return
            except MissionError as error:
                if not tries_left:
                    raise
                self.mission.say(f"The robot tries it again. {error}")

    def park(self, arm: tuple, place: tuple):
        """
        Drive straight to a place next to an arm (x, y, heading, seen from the arm), and stop there precisely. It may go
        sideways. This doesn't use Nav2, which would stay further away from the table.
        """
        start, arrived = self.mission.seconds(), None
        while arrived is None or self.mission.seconds() - arrived < 0.5:
            x, y, turn = seen_from(self.place_at(arm), place)
            command = TwistStamped()
            command.twist.linear.x = float(np.clip(1.2 * x, -0.2, 0.2))
            command.twist.linear.y = float(np.clip(1.2 * y, -0.2, 0.2))
            command.twist.angular.z = float(np.clip(1.5 * turn, -0.6, 0.6))
            self.velocity.publish(command)

            if np.hypot(x, y) > 0.015 or abs(turn) > 0.03:
                arrived = None
            elif arrived is None:
                arrived = self.mission.seconds()
            if self.mission.seconds() - start > 40.0:
                raise MissionError(f"The robot can't park. It is {x:.2f}, {y:.2f} m away from its place")
            self.mission.wait(0.05)

        # Stand still before an arm reaches for the parcels
        self.velocity.publish(TwistStamped())
        self.mission.wait(0.5)


class Drone:
    """The drone that follows the ground robot."""

    def __init__(self, mission: Mission, robot: GroundRobot):
        self.mission = mission
        self.robot = robot
        self.state = None
        self.position = None
        self.following = False
        mission.create_subscription(String, "/drone0/state", self._receive_state, 10)
        mission.create_subscription(PoseStamped, "/drone0/pose", self._receive_pose, 10)
        self.goal = mission.create_publisher(PoseStamped, "/drone0/goal_pose", 10)
        self.services = {name: mission.create_client(Trigger, f"/drone0/{name}") for name in ("takeoff", "land")}
        mission.create_timer(0.1, self._follow)

    def _receive_state(self, message: String):
        self.state = message.data

    def _receive_pose(self, message: PoseStamped):
        self.position = np.array([message.pose.position.x, message.pose.position.y])

    def is_ready(self) -> bool:
        services = all(service.service_is_ready() for service in self.services.values())
        return self.position is not None and self.state is not None and services

    def call(self, name: str):
        """Tell the drone to take off or to land. Right after the start PX4 needs some seconds until it can."""
        for _ in range(20):
            future = self.services[name].call_async(Trigger.Request())
            self.mission.wait_until(future.done, f"an answer of the drone about this: {name}", 10.0)
            if future.result().success:
                return
            self.mission.wait(2.0)
        raise MissionError(f"The drone refuses to {name}: {future.result().message}")

    def fly_to(self, x: float, y: float):
        """Send the drone to a point, without waiting until it is there."""
        goal = PoseStamped()
        goal.header.frame_id = "map"
        goal.pose.position.x, goal.pose.position.y, goal.pose.position.z = float(x), float(y), FLIGHT_HEIGHT
        goal.pose.orientation.w = 1.0
        self.goal.publish(goal)

    def _follow(self):
        """Stay above the robot. This is called ten times per second."""
        place = self.robot.place()
        if self.following and place is not None:
            self.fly_to(*place[:2])

    def go_home(self):
        """Fly back to the pad and land there."""
        self.following = False
        self.fly_to(*DRONE_PAD)
        self.mission.wait_until(lambda: np.linalg.norm(self.position - DRONE_PAD) < 0.1, "the drone flies to its pad", 60.0)
        self.mission.wait(3.0)
        self.call("land")
        self.mission.wait_until(lambda: self.state == "on the ground", "the drone lands", 40.0)
