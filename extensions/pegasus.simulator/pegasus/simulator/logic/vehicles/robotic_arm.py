"""
| File: robotic_arm.py
| License: BSD-3-Clause
| Description: Definition of the RoboticArm class, which is used as the base for all the arms that are bolted down.
"""
__all__ = ["RoboticArm", "RoboticArmConfig"]

import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade

from pegasus.simulator.logic.vehicles.vehicle import Vehicle


class RoboticArmConfig:
    """
    A data class that is used for configuring a RoboticArm. To add another arm, fill in its numbers in a class that
    inherits this one, such as MyCobot280Config.
    """

    def __init__(self):

        # Name of the arm in the stage
        self.stage_prefix = "robotic_arm"

        # The USD file of the arm, for example made with tools/import_robot.py --fixed-base
        self.usd_file = ""

        # The main part of the arm in that file
        self.body = "/Geometry/base_link"

        # The names of the joints, from the base to the hand
        self.joints = []

        # The joint that opens and closes the gripper, and the joints that follow it as {joint name: factor}
        self.gripper_joint = ""
        self.gripper_followers = {}

        # The motors of the arm and of the gripper: stiffness [Nm/rad], damping [Nm s/rad], strongest torque [Nm] and
        # inertia of the motor itself [kg m^2]. Without the last one, light fingers sink into what they hold
        self.arm_motor = [1000.0, 15.0, 56.0, 0.0]
        self.gripper_motor = [10.0, 0.1, 0.3, 1e-4]

        # The sensors, graphical sensors and graphs of the arm, as for the multirotors
        self.sensors = []
        self.graphical_sensors = []
        self.graphs = []

        # The backends that control the arm. The input_reference() of the first one gives the positions that the joints
        # should have, as {joint name: position [rad]}. The joints that follow the gripper are left out
        self.backends = []


class RoboticArm(Vehicle):
    """
    An arm with a gripper. The motor in each joint pulls it to the position that the backend asks for. The gripper holds
    things by friction only, like a real one, so it can also lose them.
    """

    def __init__(self, stage_prefix: str, config: RoboticArmConfig, init_pos=[0.0, 0.0, 0.0], init_orientation=[0.0, 0.0, 0.0, 1.0]):
        """Initializes the arm

        Args:
            stage_prefix (str): The name the arm will present in the simulator when spawned.
            config (RoboticArmConfig): The description of the arm.
            init_pos (list): The position of the base of the arm in the inertial frame (in ENU convention).
            init_orientation (list): The orientation of the base of the arm in quaternion [qx, qy, qz, qw].
        """
        self.config = config
        self.BODY = config.body
        super().__init__(
            stage_prefix, config.usd_file, init_pos, init_orientation,
            config.sensors, config.graphical_sensors, config.graphs, config.backends
        )

        # Isaac Sim places the part where the physics engine starts to count, which is a joint here. Place the whole arm
        place = UsdGeom.Xformable(self.root_prim)
        place.AddTranslateOp().Set(Gf.Vec3d(*map(float, init_pos)))
        place.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Quatd(float(init_orientation[3]), *map(float, init_orientation[:3])))

        self._set_up_joints()

    def _set_up_joints(self):
        """Give each joint its motor, and the gripper its grip."""
        config = self.config
        motors = {name: config.arm_motor for name in config.joints}
        motors.update({name: config.gripper_motor for name in [config.gripper_joint, *config.gripper_followers] if name})

        joints = {prim.GetName(): prim for prim in Usd.PrimRange(self.root_prim) if prim.IsA(UsdPhysics.Joint)}
        missing = [name for name in motors if name not in joints]
        if missing:
            raise ValueError(f"No joints named {missing} in {config.usd_file}. It has {sorted(joints)}")

        for name, (stiffness, damping, torque, inertia) in motors.items():
            drive = UsdPhysics.DriveAPI.Apply(joints[name], "angular")
            drive.CreateTypeAttr("force")
            drive.CreateStiffnessAttr(float(np.radians(stiffness)))  # USD uses degrees
            drive.CreateDampingAttr(float(np.radians(damping)))
            drive.CreateMaxForceAttr(torque)
            joints[name].AddAppliedSchema("PhysxJointAPI")
            joints[name].CreateAttribute("physxJoint:armature", Sdf.ValueTypeNames.Float).Set(inertia)

        # Parts of the arm may overlap where they are joined. Small things in the gripper need an exact calculation
        root = next(prim for prim in Usd.PrimRange(self.root_prim) if prim.HasAPI(UsdPhysics.ArticulationRootAPI))
        root.AddAppliedSchema("PhysxArticulationAPI")
        root.CreateAttribute("physxArticulation:enabledSelfCollisions", Sdf.ValueTypeNames.Bool).Set(False)
        root.CreateAttribute("physxArticulation:solverPositionIterationCount", Sdf.ValueTypeNames.Int).Set(32)
        root.CreateAttribute("physxArticulation:solverVelocityIterationCount", Sdf.ValueTypeNames.Int).Set(4)

        # Rubber on the fingers
        rubber = UsdShade.Material.Define(self._current_stage, self._stage_prefix + "/rubber")
        physics = UsdPhysics.MaterialAPI.Apply(rubber.GetPrim())
        physics.CreateStaticFrictionAttr(1.0)
        physics.CreateDynamicFrictionAttr(1.0)
        rubber.GetPrim().AddAppliedSchema("PhysxMaterialAPI")
        rubber.GetPrim().CreateAttribute("physxMaterial:frictionCombineMode", Sdf.ValueTypeNames.Token).Set("max")
        for name in [config.gripper_joint, *config.gripper_followers]:
            if name:
                finger = self._current_stage.GetPrimAtPath(UsdPhysics.Joint(joints[name]).GetBody1Rel().GetTargets()[0])
                UsdShade.MaterialBindingAPI.Apply(finger).Bind(rubber, UsdShade.Tokens.strongerThanDescendants, "physics")

    def update(self, dt: float):
        """
        Method that moves the joints to the positions that the first backend asks for. It is called on every physics step.

        Args:
            dt (float): The time elapsed between the previous and current function calls (s).
        """
        targets = dict(self._backends[0].input_reference()) if self._backends else {}
        if self.config.gripper_joint in targets:
            for name, factor in self.config.gripper_followers.items():
                targets[name] = factor * targets[self.config.gripper_joint]
        if targets:
            physics = self.get_dc_interface()
            physics.set_dof_position_targets(physics.get_articulation(self._stage_prefix), targets)

        # Call the update methods in all backends
        for backend in self._backends:
            backend.update(dt)
