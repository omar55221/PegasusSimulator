"""
| File: mycobot_280.py
| License: BSD-3-Clause
| Description: The Elephant Robotics myCobot 280, a small arm with six joints and a gripper. The model comes from Automatic
| Addison (https://github.com/automaticaddison/mycobot_ros2), and so do the names of the joints and controllers.
"""
__all__ = ["MyCobot280", "MyCobot280Config"]

from pegasus.simulator.logic.backends import ROS2RoboticArmBackend
from pegasus.simulator.logic.vehicles.robotic_arm import RoboticArm, RoboticArmConfig
from pegasus.simulator.params import ROBOTIC_ARMS


class MyCobot280Config(RoboticArmConfig):

    def __init__(self):
        super().__init__()
        self.stage_prefix = "mycobot_280"
        self.usd_file = ROBOTIC_ARMS["myCobot 280"]

        self.joints = [
            "link1_to_link2", "link2_to_link3", "link3_to_link4", "link4_to_link5", "link5_to_link6", "link6_to_link6_flange"
        ]

        # The gripper is open at 0 and closed at -0.7
        self.gripper_joint = "gripper_controller"
        self.gripper_followers = {
            "gripper_base_to_gripper_left2": 1.0,
            "gripper_left3_to_gripper_left1": -1.0,
            "gripper_base_to_gripper_right3": -1.0,
            "gripper_base_to_gripper_right2": -1.0,
            "gripper_right3_to_gripper_right1": 1.0
        }

        self.backends = [ROS2RoboticArmBackend()]


class MyCobot280(RoboticArm):

    # The arm stands on its base plate, whose bottom is this far below the frame of the base [m]
    BASE_HEIGHT = 0.03

    def __init__(self, stage_prefix: str = "/World/mycobot_280", init_pos=[0.0, 0.0, 0.03], init_orientation=[0.0, 0.0, 0.0, 1.0], config=None):
        """Initializes the arm

        Args:
            stage_prefix (str): The name the arm will present in the simulator when spawned.
            init_pos (list): The position of the frame of the base in the inertial frame, BASE_HEIGHT above the ground or table.
            init_orientation (list): The orientation of the base in quaternion [qx, qy, qz, qw].
            config (MyCobot280Config, optional): Defaults to MyCobot280Config().
        """
        super().__init__(stage_prefix, MyCobot280Config() if config is None else config, init_pos, init_orientation)
