"""
| File: occupancy_map.py
| License: BSD-3-Clause
| Description: Makes a map of the simulated world for the ROS 2 navigation (Nav2), without having to drive around first.
"""
__all__ = ["save_occupancy_map"]

from pathlib import Path

import carb
import numpy as np
from omni.physx import get_physx_scene_query_interface
from PIL import Image
from pxr import Usd, UsdGeom, UsdPhysics

from pegasus.simulator.logic.interface.pegasus_interface import PegasusInterface


def save_occupancy_map(file: str, resolution: float = 0.05, height: tuple = (0.1, 2.0), largest: float = 100.0):
    """
    Save a map that shows where something solid stands, seen from above. Things that can move, such as robots and parcels,
    are left out. The simulation must be playing.

    Args:
        file (str): The .yaml file to write. The picture of the map gets the same name.
        resolution (float): The size of a cell of the map [m].
        height (tuple): Only what is between these heights counts as an obstacle [m]. The floor must be below them.
        largest (float): The map ends this far from the origin of the world, however large the world is [m].
    """
    stage = PegasusInterface().world.stage
    box = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])
    size = box.ComputeWorldBound(stage.GetPrimAtPath("/World")).ComputeAlignedRange()
    lower = np.maximum(np.array(size.GetMin())[:2], -largest)
    columns, rows = np.ceil((np.minimum(np.array(size.GetMax())[:2], largest) - lower) / resolution).astype(int)

    movable = {}

    def can_move(path: str) -> bool:
        if path not in movable:
            prim = stage.GetPrimAtPath(path)
            while prim and not prim.HasAPI(UsdPhysics.RigidBodyAPI):
                prim = prim.GetParent()
            movable[path] = bool(prim)
        return movable[path]

    occupied = np.zeros((rows, columns), dtype=bool)
    half_size = carb.Float3(resolution / 2, resolution / 2, (height[1] - height[0]) / 2)
    physics = get_physx_scene_query_interface()

    for row in range(rows):
        for column in range(columns):

            def found(hit) -> bool:
                occupied[row, column] |= not can_move(hit.collision)
                return not occupied[row, column]  # look for more only if this one can move

            x, y = lower + (np.array([column, row]) + 0.5) * resolution
            physics.overlap_box(half_size, carb.Float3(x, y, sum(height) / 2), carb.Float4(0.0, 0.0, 0.0, 1.0), found, False)

    # Black is occupied and white is free. The first row of the picture is the north end of the map
    file = Path(file)
    Image.fromarray(np.where(occupied, 0, 254).astype(np.uint8)[::-1]).save(file.with_suffix(".png"))
    file.write_text(
        f"image: {file.with_suffix('.png').name}\n"
        f"mode: trinary\n"
        f"resolution: {resolution}\n"
        f"origin: [{lower[0]:.3f}, {lower[1]:.3f}, 0.0]\n"
        f"negate: 0\n"
        f"occupied_thresh: 0.65\n"
        f"free_thresh: 0.25\n"
    )
    carb.log_warn(f"Saved a map of {columns * resolution:.0f} x {rows * resolution:.0f} m to {file}")
