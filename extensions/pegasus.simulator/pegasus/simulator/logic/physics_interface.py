"""
| File: physics_interface.py
| License: BSD-3-Clause. Copyright (c) 2023, Marcelo Jacinto. All rights reserved.
| Description: The handful of rigid body and joint operations that Pegasus needs from the physics engine. Pegasus used to
| get them from the "omni.isaac.dynamic_control" extension, which was removed in Isaac Sim 6.0. This class offers the same
| operations on top of "omni.physics.tensors".
"""
__all__ = ["PhysicsInterface", "RigidBodyPose"]

from collections import namedtuple

import carb
import numpy as np
import omni.physics.tensors
import omni.usd
from pxr import Usd, UsdPhysics
from scipy.spatial.transform import Rotation

# Position [x, y, z] and orientation [qx, qy, qz, qw]
RigidBodyPose = namedtuple("RigidBodyPose", ["p", "r"])


class PhysicsInterface:
    """
    Access to the rigid bodies and joints of a vehicle while the simulation is playing. The handles that it gives out are
    only valid until the simulation is stopped, so a new PhysicsInterface must be created every time it starts.
    """

    def __init__(self):
        self._view = omni.physics.tensors.create_simulation_view("numpy", stage_id=omni.usd.get_context().get_stage_id())
        self._view.set_subspace_roots("/")
        self._bodies = {}
        self._articulations = {}
        self._index = np.zeros(1, dtype=np.int32)

    # ------------------------------
    # Rigid bodies
    # ------------------------------

    def get_rigid_body(self, prim_path: str):
        """Get a handle to the rigid body at a given prim path."""
        if prim_path not in self._bodies:
            body = self._view.create_rigid_body_view(prim_path)
            if body is None or body.count != 1:
                raise RuntimeError(f"Expected one rigid body at '{prim_path}'")
            self._bodies[prim_path] = body
        return self._bodies[prim_path]

    def get_rigid_body_pose(self, body) -> RigidBodyPose:
        """Get the pose of a rigid body in the inertial frame."""
        transform = np.asarray(body.get_transforms(), dtype=float).reshape(-1)
        return RigidBodyPose(transform[0:3].copy(), transform[3:7].copy())

    def get_rigid_body_linear_velocity(self, body) -> np.ndarray:
        """Get the linear velocity of a rigid body, expressed in the inertial frame [m/s]."""
        return np.asarray(body.get_velocities(), dtype=float).reshape(-1)[0:3].copy()

    def get_rigid_body_angular_velocity(self, body) -> np.ndarray:
        """Get the angular velocity of a rigid body, expressed in the inertial frame [rad/s]."""
        return np.asarray(body.get_velocities(), dtype=float).reshape(-1)[3:6].copy()

    def get_center_of_mass(self, body) -> np.ndarray:
        """Get the position of the center of mass of a rigid body, expressed in the frame of that body [m]."""
        return np.asarray(body.get_coms(), dtype=float).reshape(-1)[0:3].copy()

    def get_relative_body_poses(self, parent, bodies) -> list:
        """Get the poses of a list of rigid bodies, expressed in the frame of the parent rigid body."""
        origin = self.get_rigid_body_pose(parent)
        to_parent = Rotation.from_quat(origin.r).inv()
        poses = [self.get_rigid_body_pose(body) for body in bodies]
        return [RigidBodyPose(to_parent.apply(pose.p - origin.p), (to_parent * Rotation.from_quat(pose.r)).as_quat()) for pose in poses]

    def apply_body_force(self, body, force, pos, is_global: bool = False):
        """Apply a force [N] at a position [m] of a rigid body, both expressed in the frame of that body by default."""
        self._apply(body, force, [0.0, 0.0, 0.0], pos, is_global)

    def apply_body_torque(self, body, torque, is_global: bool = False):
        """Apply a torque [Nm] to a rigid body, expressed in the frame of that body by default."""
        self._apply(body, [0.0, 0.0, 0.0], torque, None, is_global)

    def _apply(self, body, force, torque, pos, is_global):
        body.apply_forces_and_torques_at_position(
            np.array([force], dtype=np.float32),
            np.array([torque], dtype=np.float32),
            None if pos is None else np.array([pos], dtype=np.float32),
            self._index,
            is_global,
        )

    # ------------------------------
    # Joints
    # ------------------------------

    def get_articulation(self, prim_path: str):
        """Get a handle to the articulation of the robot at a given prim path, or None if there is not one."""
        if prim_path not in self._articulations:
            stage = omni.usd.get_context().get_stage()
            root = next(
                (prim for prim in Usd.PrimRange(stage.GetPrimAtPath(prim_path)) if prim.HasAPI(UsdPhysics.ArticulationRootAPI)),
                None
            )
            articulation = self._view.create_articulation_view(str(root.GetPath())) if root else None
            if articulation is None or articulation.count != 1:
                carb.log_warn(f"No articulation found at '{prim_path}'. Its joints will not move")
                articulation = None
            self._articulations[prim_path] = articulation
        return self._articulations[prim_path]

    def set_dof_velocities(self, articulation, velocities: dict):
        """Set the velocity of some joints of an articulation, given as {joint name: velocity [rad/s]}."""
        if articulation is None:
            return
        names = articulation.shared_metatype.dof_names
        data = np.array(articulation.get_dof_velocities(), dtype=np.float32).reshape(1, -1)
        for name, velocity in velocities.items():
            if name in names:
                data[0, names.index(name)] = velocity
        articulation.set_dof_velocities(data, self._index)

    def get_dof_names(self, articulation) -> list:
        """Get the names of the joints of an articulation that can move."""
        return list(articulation.shared_metatype.dof_names)

    def get_dof_states(self, articulation) -> tuple:
        """Get the positions [rad] and velocities [rad/s] of the joints of an articulation, in the order of their names."""
        positions = np.asarray(articulation.get_dof_positions(), dtype=float).reshape(-1)
        velocities = np.asarray(articulation.get_dof_velocities(), dtype=float).reshape(-1)
        return positions.copy(), velocities.copy()

    def set_dof_position_targets(self, articulation, positions: dict):
        """Set the position that the drives of some joints should hold, given as {joint name: position [rad]}."""
        names = articulation.shared_metatype.dof_names
        data = np.array(articulation.get_dof_position_targets(), dtype=np.float32).reshape(1, -1)
        for name, position in positions.items():
            data[0, names.index(name)] = position
        articulation.set_dof_position_targets(data, self._index)

    def get_mass_properties(self, articulation) -> tuple:
        """
        Get the mass of a whole articulation [kg], its center of mass [m] and its moment of inertia around the vertical
        axis through that center [kg m^2]. The center is expressed in the frame of the first link.
        """
        masses = np.asarray(articulation.get_masses(), dtype=float).reshape(-1)
        links = np.asarray(articulation.get_link_transforms(), dtype=float).reshape(-1, 7)
        centers = np.asarray(articulation.get_coms(), dtype=float).reshape(-1, 7)
        inertias = np.asarray(articulation.get_inertias(), dtype=float).reshape(-1, 3, 3)

        to_root = Rotation.from_quat(links[0, 3:]).inv()
        rotations = [to_root * Rotation.from_quat(link[3:]) for link in links]
        positions = np.array([
            to_root.apply(link[:3] - links[0, :3]) + rotation.apply(center[:3])
            for link, rotation, center in zip(links, rotations, centers)
        ])
        center = masses @ positions / masses.sum()
        inertia = sum(
            (rotation.as_matrix() @ tensor @ rotation.as_matrix().T)[2, 2] + mass * np.sum((position - center)[:2] ** 2)
            for mass, rotation, tensor, position in zip(masses, rotations, inertias, positions)
        )
        return masses.sum(), center, inertia
