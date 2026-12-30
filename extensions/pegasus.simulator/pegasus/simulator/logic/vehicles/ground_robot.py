"""
| File: ground_robot.py
| License: BSD-3-Clause
| Description: Definition of the GroundRobot class, which is used as the base for all the robots that drive on wheels.
"""
__all__ = ["GroundRobot", "GroundRobotConfig"]

import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade
from scipy.spatial.transform import Rotation

from pegasus.simulator.logic.vehicles.vehicle import Vehicle


class GroundRobotConfig:
    """
    A data class that is used for configuring a GroundRobot. To add another robot, fill in its numbers in a class that
    inherits this one, such as RosmasterX3Config.
    """

    def __init__(self):

        # Name of the robot in the stage
        self.stage_prefix = "ground_robot"

        # The USD file of the robot, for example made with tools/import_robot.py
        self.usd_file = ""

        # The main part of the robot in that file
        self.body = "/Geometry/base_footprint"

        # The radius and the width of the wheels [m]
        self.wheel_radius = 0.0
        self.wheel_width = 0.0

        # The driven wheels, as {joint name: rollers}. Rollers is 0 for a normal wheel, and for a mecanum wheel 1 or -1:
        # -1 for the front left and back right wheel, 1 for the front right and back left wheel
        self.wheels = {}

        # The fastest speeds that the robot accepts, forwards, sideways [m/s] and turning [rad/s].
        # A robot that can't drive sideways has 0 in the middle
        self.max_velocity = [0.0, 0.0, 0.0]

        # The strongest acceleration that the wheels can transfer to the ground, driving [m/s^2] and turning [rad/s^2]
        self.max_acceleration = [3.0, 10.0]

        # The sensors, graphical sensors and graphs of the robot, as for the multirotors
        self.sensors = []
        self.graphical_sensors = []
        self.graphs = []

        # The backends that control the robot. The input_reference() of the first one gives the velocity that the robot
        # should drive with: [forwards, to the left, turning to the left] in m/s, m/s and rad/s
        self.backends = []


class GroundRobot(Vehicle):
    """
    A robot that drives on normal or mecanum wheels.

    The wheels don't pull the robot over the ground by friction. Instead, a force on its body makes the robot follow the
    commanded velocity, never stronger than what the wheels could transfer to the ground, and the wheels turn along. This
    way a mecanum robot drives sideways without a simulation of each small roller, and it still stops at a wall. The robot
    itself stands on balls without friction, hidden in its wheels, because cylinders shake when they slide over a floor.
    """

    def __init__(self, stage_prefix: str, config: GroundRobotConfig, init_pos=[0.0, 0.0, 0.0], init_orientation=[0.0, 0.0, 0.0, 1.0]):
        """Initializes the robot

        Args:
            stage_prefix (str): The name the robot will present in the simulator when spawned.
            config (GroundRobotConfig): The description of the robot.
            init_pos (list): The initial position of the robot in the inertial frame (in ENU convention).
            init_orientation (list): The initial orientation of the robot in quaternion [qx, qy, qz, qw].
        """
        self.config = config
        self.BODY = config.body

        # The commanded velocity, and the mass and shape of the robot. The last ones are read when the simulation starts
        self.velocity_command = np.zeros(3)
        self._mass = None

        super().__init__(
            stage_prefix, config.usd_file, init_pos, init_orientation,
            config.sensors, config.graphical_sensors, config.graphs, config.backends
        )

        self._wheels = self._find_wheels()
        self._stand_on_balls()

    @property
    def wheels(self) -> dict:
        """The joints of the driven wheels, as {joint name: UsdPhysics.Joint}."""
        return self._wheels

    def _find_wheels(self) -> dict:
        """Find the joints of the wheels in the USD file, as {joint name: joint}."""
        joints = {prim.GetName(): UsdPhysics.Joint(prim) for prim in Usd.PrimRange(self.root_prim) if prim.IsA(UsdPhysics.Joint)}
        missing = [name for name in self.config.wheels if name not in joints]
        if missing:
            raise ValueError(f"No joints named {missing} in {self.config.usd_file}. It has {sorted(joints)}")
        return {name: joints[name] for name in self.config.wheels}

    def _stand_on_balls(self):
        """Replace the collision shape of each wheel by a ball without friction that ends where the wheel ends."""
        stage = self._current_stage

        # The drive force already contains the grip of the wheels, so nothing else may hold the robot back
        material = UsdShade.Material.Define(stage, self._stage_prefix + "/no_friction")
        physics = UsdPhysics.MaterialAPI.Apply(material.GetPrim())
        physics.CreateStaticFrictionAttr(0.0)
        physics.CreateDynamicFrictionAttr(0.0)
        physics.CreateRestitutionAttr(0.0)
        material.GetPrim().AddAppliedSchema("PhysxMaterialAPI")
        for name in ("friction", "restitution"):
            material.GetPrim().CreateAttribute(f"physxMaterial:{name}CombineMode", Sdf.ValueTypeNames.Token).Set("min")
        UsdShade.MaterialBindingAPI.Apply(self.root_prim).Bind(material, UsdShade.Tokens.weakerThanDescendants, "physics")

        for name, joint in self._wheels.items():
            for prim in Usd.PrimRange(stage.GetPrimAtPath(joint.GetBody1Rel().GetTargets()[0])):
                if prim.HasAPI(UsdPhysics.CollisionAPI):
                    UsdPhysics.CollisionAPI(prim).CreateCollisionEnabledAttr(False)

            x, y, z = joint.GetLocalPos0Attr().Get()
            inwards = -np.sign(y) * (self.config.wheel_radius - self.config.wheel_width / 2)
            ball = UsdGeom.Sphere.Define(stage, f"{self._stage_prefix}{self.BODY}/{name}_ball")
            ball.CreateRadiusAttr(self.config.wheel_radius)
            ball.CreatePurposeAttr(UsdGeom.Tokens.guide)
            ball.AddTranslateOp().Set(Gf.Vec3d(x, y + inwards, z))
            UsdPhysics.CollisionAPI.Apply(ball.GetPrim())

    def start(self):
        """The mass is read again each time the simulation starts, together with the other handles to the physics engine"""
        self.velocity_command = np.zeros(3)
        self._mass = None

    def update_state(self, dt: float):
        """
        Method that is called at every physics step to retrieve and update the current state of the robot. The physics
        engine gives the velocity of the center of mass, here it becomes the velocity of the origin of the body.

        Args:
            dt (float): The time elapsed between the previous and current function calls (s).
        """
        physics = self.get_dc_interface()
        body = physics.get_rigid_body(self._stage_prefix + self.BODY)
        pose = physics.get_rigid_body_pose(body)
        rotation = Rotation.from_quat(pose.r)
        angular_velocity = physics.get_rigid_body_angular_velocity(body)
        to_origin = rotation.apply(-physics.get_center_of_mass(body))
        linear_velocity = physics.get_rigid_body_linear_velocity(body) + np.cross(angular_velocity, to_origin)

        self._state.linear_acceleration = (linear_velocity - self._state.linear_velocity) / dt
        self._state.position = pose.p
        self._state.attitude = pose.r
        self._state.linear_velocity = linear_velocity
        self._state.linear_body_velocity = rotation.inv().apply(linear_velocity)
        self._state.angular_velocity = rotation.inv().apply(angular_velocity)

    def update(self, dt: float):
        """
        Method that computes and applies the drive force and turns the wheels. It is called on every physics step.

        Args:
            dt (float): The time elapsed between the previous and current function calls (s).
        """
        physics = self.get_dc_interface()
        articulation = physics.get_articulation(self._stage_prefix)
        if self._mass is None:
            self._mass, self._center, self._inertia = physics.get_mass_properties(articulation)

        # Get the desired velocity from the first backend
        command = self._backends[0].input_reference() if self._backends else np.zeros(3)
        limit = np.array(self.config.max_velocity)
        self.velocity_command = np.clip(np.asarray(command, dtype=float), -limit, limit)

        # The acceleration that reaches it in this step, as far as the grip of the wheels allows
        velocity = np.array([*self._state.linear_body_velocity[:2], self._state.angular_velocity[2]])
        acceleration = (self.velocity_command - velocity) / dt
        drive_limit, turn_limit = self.config.max_acceleration
        acceleration[:2] *= min(1.0, drive_limit / max(np.linalg.norm(acceleration[:2]), 1e-9))
        acceleration[2] = np.clip(acceleration[2], -turn_limit, turn_limit)

        # Wheels in the air don't pull
        upright = Rotation.from_quat(self._state.attitude).apply([0.0, 0.0, 1.0])[2] > 0.7
        if upright:
            self.apply_force([self._mass * acceleration[0], self._mass * acceleration[1], 0.0], list(self._center), self.BODY)
            self.apply_torque([0.0, 0.0, self._inertia * acceleration[2]], self.BODY)

        # Turn the wheels as fast as the ground moves below them
        physics.set_dof_velocities(articulation, self.wheel_velocities(velocity))

        # Call the update methods in all backends
        for backend in self._backends:
            backend.update(dt)

    def wheel_velocities(self, velocity) -> dict:
        """
        The speed of each wheel when the robot drives with a given velocity.

        Args:
            velocity (list): The velocity [forwards, to the left, turning to the left] in m/s, m/s and rad/s.

        Returns:
            dict: The speed of each wheel joint [rad/s].
        """
        forwards, left, turning = velocity
        speeds = {}
        for name, joint in self._wheels.items():
            x, y, _ = joint.GetLocalPos0Attr().Get()
            rollers = self.config.wheels[name]
            speeds[name] = (forwards - y * turning + rollers * (left + x * turning)) / self.config.wheel_radius
        return speeds
