"""
| File: ros2_robotic_arm_backend.py
| License: BSD-3-Clause
| Description: Moves a robotic arm with ROS 2, with the same actions as the controllers of ros2_control, so MoveIt works too.
"""
__all__ = ["ROS2RoboticArmBackend"]

import numpy as np
from scipy.interpolate import CubicHermiteSpline, interp1d

from pegasus.simulator.logic.backends.ros2_robot_backend import ROS2RobotBackend

# ROS2 imports
from control_msgs.action import FollowJointTrajectory, ParallelGripperCommand
from rclpy.action import ActionServer, CancelResponse, GoalResponse


class ROS2RoboticArmBackend(ROS2RobotBackend):
    """
    Moves the joints of the arm along the trajectories that come in, opens and closes the gripper, and publishes the
    positions of all joints.
    """

    def __init__(self, config: dict = {}):
        """Initialize the ROS2RoboticArmBackend class

        Args:
            config (dict): A Dictionary that contains all the parameters for configuring the backend - it can be empty or only have some of the parameters.

        Examples:
            The dictionary default parameters are

            >>> {"namespace": "",                                                # Put in front of all the topics and actions
            >>>  "arm_action": "arm_controller/follow_joint_trajectory",         # Moves the arm (control_msgs/FollowJointTrajectory)
            >>>  "gripper_action": "gripper_action_controller/gripper_cmd",      # Moves the gripper (control_msgs/ParallelGripperCommand)
            >>>  "goal_tolerance": 0.02,                                         # A joint has arrived when it is this close [rad]
            >>>  "goal_time_tolerance": 1.0,                                     # It may take this much longer than planned [s]
            >>>  "gripper_speed": 1.0}                                           # Speed of the gripper [rad/s]
        """
        super().__init__(config)

        # Where the joints should be, and what they are doing now
        self._targets = {}
        self._arm_goal = None
        self._gripper_goal = None

    def initialize(self, vehicle):
        """Method that creates the actions.

        Args:
            vehicle (RoboticArm): A reference to the arm that this backend is associated with
        """
        super().initialize(vehicle)
        for action, name, check, execute in (
            (FollowJointTrajectory, self.config.get("arm_action", "arm_controller/follow_joint_trajectory"), self._check_trajectory, self._follow),
            (ParallelGripperCommand, self.config.get("gripper_action", "gripper_action_controller/gripper_cmd"), self._check_gripper, self._grip),
        ):
            ActionServer(
                self.node, action, name, execute_callback=execute, goal_callback=check,
                cancel_callback=lambda goal: CancelResponse.ACCEPT
            )

    # ------------------------------
    # The arm
    # ------------------------------

    def _check_trajectory(self, goal: FollowJointTrajectory.Goal) -> GoalResponse:
        """Refuse a trajectory for other joints, or one that can't be followed."""
        trajectory = goal.trajectory
        times = [point.time_from_start.sec + point.time_from_start.nanosec * 1e-9 for point in trajectory.points]
        if sorted(trajectory.joint_names) != sorted(self.vehicle.config.joints):
            self.node.get_logger().error(f"The trajectory must move the joints {self.vehicle.config.joints}, not {list(trajectory.joint_names)}")
        elif not times or np.any(np.diff(times) <= 0.0):
            self.node.get_logger().error("The trajectory needs points whose times increase")
        elif any(len(point.positions) != len(trajectory.joint_names) for point in trajectory.points):
            self.node.get_logger().error("Each point of the trajectory needs a position for each joint")
        else:
            return GoalResponse.ACCEPT
        return GoalResponse.REJECT

    async def _follow(self, handle) -> FollowJointTrajectory.Result:
        """Follow a trajectory until the arm has arrived. It starts where the arm is now."""
        trajectory = handle.request.trajectory
        names = list(trajectory.joint_names)
        times = [point.time_from_start.sec + point.time_from_start.nanosec * 1e-9 for point in trajectory.points]
        positions = [list(point.positions) for point in trajectory.points]
        velocities = [list(point.velocities) for point in trajectory.points]
        if times[0] > 0.0:
            times.insert(0, 0.0)
            positions.insert(0, [self._targets[name] for name in names])
            velocities.insert(0, [0.0] * len(names))

        if len(times) == 1:
            curve = lambda time: positions[0]
        elif all(len(velocity) == len(names) for velocity in velocities):
            curve = CubicHermiteSpline(times, positions, velocities)
        else:
            curve = interp1d(times, positions, axis=0)

        # A new trajectory replaces the last one
        if self._arm_goal is not None:
            self._arm_goal["done"].set_result("aborted")
        goal = {"handle": handle, "names": names, "curve": curve, "start": self.now(), "end": times[-1], "done": self._executor.create_future()}
        self._arm_goal = goal
        outcome = await goal["done"]
        if self._arm_goal is goal:
            self._arm_goal = None

        result = FollowJointTrajectory.Result()
        if outcome == "arrived":
            handle.succeed()
        elif outcome == "canceled":
            handle.canceled()
        else:
            handle.abort()
            result.error_code = FollowJointTrajectory.Result.GOAL_TOLERANCE_VIOLATED
            result.error_string = "The arm did not arrive" if outcome == "late" else "Another trajectory came in"
        return result

    def _update_arm(self, positions: dict):
        goal = self._arm_goal
        if goal is None or goal["done"].done():
            return
        if goal["handle"].is_cancel_requested:
            goal["done"].set_result("canceled")
            return

        time = self.now() - goal["start"]
        self._targets.update(zip(goal["names"], np.asarray(goal["curve"](min(time, goal["end"])), dtype=float)))
        if time >= goal["end"]:
            error = max(abs(self._targets[name] - positions[name]) for name in goal["names"])
            if error < self.config.get("goal_tolerance", 0.02):
                goal["done"].set_result("arrived")
            elif time > goal["end"] + self.config.get("goal_time_tolerance", 1.0):
                goal["done"].set_result("late")

    # ------------------------------
    # The gripper
    # ------------------------------

    def _check_gripper(self, goal: ParallelGripperCommand.Goal) -> GoalResponse:
        """Refuse a command for another joint."""
        joint = self.vehicle.config.gripper_joint
        if len(goal.command.position) == 1 and (not goal.command.name or list(goal.command.name) == [joint]):
            return GoalResponse.ACCEPT
        self.node.get_logger().error(f"The gripper needs one position, for the joint {joint}")
        return GoalResponse.REJECT

    async def _grip(self, handle) -> ParallelGripperCommand.Result:
        """Move the gripper until it has arrived, or until it holds something."""
        if self._gripper_goal is not None:
            self._gripper_goal["done"].set_result("aborted")
        goal = {"handle": handle, "position": handle.request.command.position[0], "still": (np.inf, 0.0), "done": self._executor.create_future()}
        self._gripper_goal = goal
        outcome = await goal["done"]
        if self._gripper_goal is goal:
            self._gripper_goal = None

        result = ParallelGripperCommand.Result()
        result.state.name, positions, _ = self.vehicle.get_joint_states()
        result.state.position = positions.tolist()
        result.reached_goal = outcome == "arrived"
        result.stalled = outcome == "holds something"
        if outcome == "canceled":
            handle.canceled()
        elif outcome == "aborted":
            handle.abort()
        else:
            handle.succeed()
        return result

    def _update_gripper(self, positions: dict):
        goal = self._gripper_goal
        if goal is None or goal["done"].done():
            return
        joint = self.vehicle.config.gripper_joint
        if goal["handle"].is_cancel_requested:
            self._targets[joint] = positions[joint]
            goal["done"].set_result("canceled")
            return

        # Move the target at the speed of the gripper
        step = self.config.get("gripper_speed", 1.0) / self.RATE
        if abs(goal["position"] - self._targets[joint]) > step:
            self._targets[joint] += np.copysign(step, goal["position"] - self._targets[joint])
            return
        self._targets[joint] = goal["position"]

        # It has arrived, or something between the fingers stops it
        place, since = goal["still"]
        if abs(goal["position"] - positions[joint]) < 0.01:
            goal["done"].set_result("arrived")
        elif abs(positions[joint] - place) > 0.005:
            goal["still"] = (positions[joint], self.now())
        elif self.now() - since > 0.3:
            goal["done"].set_result("holds something")

    # ------------------------------

    def publish(self, stamp):
        """Method that sends the positions of the joints, and updates what the arm should do next.

        Args:
            stamp (Time): The current time of the simulation.
        """
        super().publish(stamp)
        names, positions, _ = self.vehicle.get_joint_states()
        self._update_gripper(dict(zip(names, positions)))

    def input_reference(self):
        """Method that returns where the joints should be.

        Returns:
            dict: The position of each joint of the arm and of the gripper [rad]
        """
        names, positions, _ = self.vehicle.get_joint_states()
        positions = dict(zip(names, positions))
        if not self._targets:
            config = self.vehicle.config
            self._targets = {name: positions[name] for name in [*config.joints, config.gripper_joint] if name}
        self._update_arm(positions)
        return self._targets

    def start(self):
        """Method that is called when the simulation starts. The arm stays where it is."""
        super().start()
        self._targets = {}

    def stop(self):
        """Method that is called when the simulation stops. Whatever the arm was doing ends."""
        super().stop()
        for goal in (self._arm_goal, self._gripper_goal):
            if goal is not None and not goal["done"].done():
                goal["done"].set_result("aborted")
