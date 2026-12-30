"""
| File: frames.py
| License: BSD-3-Clause
| Description: Finds the named frames of a robot in its USD file, such as "laser_frame", and where they are.
"""
__all__ = ["find_frame", "list_frames", "relative_pose"]

import numpy as np
from pxr import Usd, UsdGeom
from scipy.spatial.transform import Rotation


def list_frames(robot: Usd.Prim) -> list:
    """All the frames of a robot, parents before children. The prims that only hold a mesh are left out."""
    root = robot.GetPrimAtPath("Geometry")
    return [prim for prim in Usd.PrimRange(root) if prim != root and prim.GetTypeName() == "Xform" and not prim.IsInstance()]


def find_frame(robot: Usd.Prim, name: str) -> Usd.Prim:
    """The frame of a robot with a given name."""
    for prim in list_frames(robot):
        if prim.GetName() == name:
            return prim
    raise ValueError(f"'{robot.GetPath()}' has no frame '{name}'. It has {[prim.GetName() for prim in list_frames(robot)]}")


def relative_pose(prim: Usd.Prim, parent: Usd.Prim) -> tuple:
    """The pose of a prim in the frame of one of its parents, as position [x, y, z] and rotation. Ignores any scale."""
    matrix, _ = UsdGeom.XformCache().ComputeRelativeTransform(prim, parent)
    matrix = matrix.RemoveScaleShear()
    q = matrix.ExtractRotationQuat()
    return np.array(matrix.ExtractTranslation()), Rotation.from_quat([*q.GetImaginary(), q.GetReal()])
