"""
| File: rosmaster_x3.py
| License: BSD-3-Clause
| Description: The Yahboom ROSMASTER X3, a small robot with mecanum wheels, a lidar and a depth camera. The model comes from
| Automatic Addison (https://github.com/automaticaddison/yahboom_rosmaster), and so do the names of the topics.
"""
__all__ = ["RosmasterX3", "RosmasterX3Config"]

from pxr import Gf, UsdGeom, UsdPhysics, UsdShade

from pegasus.simulator.logic.backends import ROS2GroundRobotBackend
from pegasus.simulator.logic.graphical_sensors import MonocularCamera
from pegasus.simulator.logic.sensors import IMU, Lidar2D
from pegasus.simulator.logic.vehicles.ground_robot import GroundRobot, GroundRobotConfig
from pegasus.simulator.params import GROUND_ROBOTS


class RosmasterX3Config(GroundRobotConfig):

    def __init__(self):
        super().__init__()
        self.stage_prefix = "rosmaster_x3"
        self.usd_file = GROUND_ROBOTS["ROSMASTER X3"]

        self.wheel_radius = 0.0325
        self.wheel_width = 0.0304
        self.wheels = {
            "front_left_wheel_joint": -1,
            "front_right_wheel_joint": 1,
            "back_left_wheel_joint": 1,
            "back_right_wheel_joint": -1
        }
        self.max_velocity = [1.0, 1.0, 5.0]

        # A tray on top of the robot, to carry parcels
        self.tray = False

        # The depth camera. It is off by default because its images take graphics memory and time
        self.camera = False

        self.sensors = [Lidar2D(), IMU({"update_rate": 15.0})]
        self.backends = [ROS2GroundRobotBackend({
            "cmd_vel_topic": "mecanum_drive_controller/cmd_vel",
            "odom_topic": "mecanum_drive_controller/odom",
            "camera_frame": "cam_1_depth_optical_frame"
        })]


class RosmasterX3(GroundRobot):

    # The inner size of the tray, and the middle of its floor in the frame of the body [m]
    TRAY_SIZE = [0.16, 0.12, 0.025]
    TRAY_POSITION = [-0.015, 0.0, 0.241]

    def __init__(self, stage_prefix: str = "/World/rosmaster_x3", init_pos=[0.0, 0.0, 0.0325], init_orientation=[0.0, 0.0, 0.0, 1.0], config=None):
        """Initializes the robot

        Args:
            stage_prefix (str): The name the robot will present in the simulator when spawned.
            init_pos (list): The initial position of the axles in the inertial frame. Their height is the wheel radius.
            init_orientation (list): The initial orientation of the robot in quaternion [qx, qy, qz, qw].
            config (RosmasterX3Config, optional): Defaults to RosmasterX3Config().
        """
        config = RosmasterX3Config() if config is None else config
        if config.camera:
            config.graphical_sensors = [*config.graphical_sensors, self._create_camera()]
        super().__init__(stage_prefix, config, init_pos, init_orientation)
        if config.tray:
            self._add_tray()

    @staticmethod
    def _create_camera() -> MonocularCamera:
        """The depth camera on the front of the robot. It looks up a little."""
        width, height, focal_length = 424, 240, 223.4
        return MonocularCamera("cam_1", {
            "position": [0.105, 0.0, 0.0825],
            "orientation": [0.0, 28.65, 180.0],
            "resolution": (width, height),
            "intrinsics": [[focal_length, 0.0, width / 2], [0.0, focal_length, height / 2], [0.0, 0.0, 1.0]],
            "frequency": 15
        })

    def _add_tray(self):
        """Put a tray on four posts, above the lidar and the display."""
        stage = self._current_stage
        path = f"{self._stage_prefix}{self.BODY}/tray"
        UsdGeom.Xform.Define(stage, path).AddTranslateOp().Set(Gf.Vec3d(*self.TRAY_POSITION))

        # Parcels don't slide around in it
        rubber = UsdShade.Material.Define(stage, path + "/rubber")
        physics = UsdPhysics.MaterialAPI.Apply(rubber.GetPrim())
        physics.CreateStaticFrictionAttr(1.0)
        physics.CreateDynamicFrictionAttr(1.0)

        def box(name: str, center, size, solid: bool = True):
            cube = UsdGeom.Cube.Define(stage, f"{path}/{name}")
            cube.CreateSizeAttr(1.0)
            cube.CreateDisplayColorAttr([Gf.Vec3f(0.9, 0.45, 0.05)])
            cube.AddTranslateOp().Set(Gf.Vec3d(*center))
            cube.AddScaleOp().Set(Gf.Vec3f(*size))
            if solid:
                UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
                UsdShade.MaterialBindingAPI.Apply(cube.GetPrim()).Bind(rubber, UsdShade.Tokens.strongerThanDescendants, "physics")

        length, width, height = self.TRAY_SIZE
        wall = 0.003
        box("floor", [0.0, 0.0, -wall / 2], [length + 2 * wall, width + 2 * wall, wall])
        for name, side in (("front", 1), ("back", -1)):
            box(name, [side * (length + wall) / 2, 0.0, height / 2], [wall, width + 2 * wall, height])
        for name, side in (("left", 1), ("right", -1)):
            box(name, [0.0, side * (width + wall) / 2, height / 2], [length, wall, height])
        for i, (x, y) in enumerate([(0.08, 0.04), (0.08, -0.04), (-0.08, 0.055), (-0.08, -0.055)]):
            box(f"post{i}", [x, y, -wall - 0.069], [0.006, 0.006, 0.138], solid=False)
