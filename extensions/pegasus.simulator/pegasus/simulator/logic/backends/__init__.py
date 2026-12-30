"""
| Author: Marcelo Jacinto (marcelo.jacinto@tecnico.ulisboa.pt)
| License: BSD-3-Clause. Copyright (c) 2023, Marcelo Jacinto. All rights reserved.
"""

from .backend import Backend, BackendConfig
from .px4_mavlink_backend import PX4MavlinkBackend, PX4MavlinkBackendConfig
from .ardupilot_mavlink_backend import ArduPilotMavlinkBackend, ArduPilotMavlinkBackendConfig

# Check if the ROS2 package is installed
try:
    from .ros2_backend import ROS2Backend
    from .ros2_ground_robot_backend import ROS2GroundRobotBackend
    from .ros2_robotic_arm_backend import ROS2RoboticArmBackend
    from .ros2_px4_backend import ROS2PX4Backend
except Exception as error:
    import carb
    carb.log_warn(f"ROS2 package not installed. The ROS2 backends will not be available: {error}")
