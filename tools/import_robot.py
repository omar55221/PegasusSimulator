#!/usr/bin/env python
"""
| File: import_robot.py
| License: BSD-3-Clause
| Description: Turns a robot description (URDF) into a robot that Pegasus can load:
|
|     isaac_run tools/import_robot.py my_robot.urdf --name MyRobot              (a robot that drives)
|     isaac_run tools/import_robot.py my_arm.urdf --name MyArm --fixed-base     (an arm that is bolted down)
|
| The result is written to assets/Robots/<name>. Isaac Sim's own URDF importer does the conversion. Before that, this tool
| cleans the meshes, because the importer of Isaac Sim 6.3 moves some parts of .dae files to the wrong place, and tilts
| parts whose mesh is scaled. It works without a graphics card.
"""

import argparse
import os
import shutil
import sys
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

ROBOTS_FOLDER = Path(__file__).resolve().parents[1] / "extensions/pegasus.simulator/pegasus/simulator/assets/Robots"

parser = argparse.ArgumentParser(description="Import a robot from a URDF file into Pegasus")
parser.add_argument("urdf", help="URDF file. Make one from a .xacro file with: xacro robot.urdf.xacro > robot.urdf")
parser.add_argument("--name", required=True, help="name of the new folder in assets/Robots")
parser.add_argument("--fixed-base", action="store_true", help="bolt the robot down, for example an arm")
parser.add_argument("--package", action="append", default=[], metavar="NAME=FOLDER", help="where to find a package:// path")
parser.add_argument("--accuracy", type=float, default=0.1, help="allowed mean error when simplifying meshes [mm]")
args, _ = parser.parse_known_args()

# Start Isaac Sim without a window
from isaacsim import SimulationApp  # must come first, it makes the other Isaac Sim modules available
simulation_app = SimulationApp({"headless": True})

from isaacsim.core.utils.extensions import enable_extension
for extension in ("isaacsim.asset.importer.urdf", "isaacsim.robot.schema", "omni.scene.optimizer.core"):
    enable_extension(extension)
simulation_app.update()

import numpy as np
import trimesh
from isaacsim.asset.importer.urdf import URDFImporter, URDFImporterConfig
from pxr import Sdf, Usd, UsdPhysics
from scipy.spatial.transform import Rotation


def find_file(name: str, urdf: Path) -> Path:
    """Find a mesh, given as a normal path, as file:// or as package://."""
    if name.startswith("package://"):
        package, _, rest = name[len("package://"):].partition("/")
        folders = dict(entry.split("=", 1) for entry in args.package)
        candidates = [folders[package]] if package in folders else []
        candidates += [f"{prefix}/share/{package}" for prefix in os.environ.get("AMENT_PREFIX_PATH", "").split(":") if prefix]
        candidates += Path("/opt/ros").glob(f"*/share/{package}")
        for folder in candidates:
            if (Path(folder) / rest).is_file():
                return Path(folder) / rest
        sys.exit(f"Can't find {name}. Add: --package {package}=FOLDER")
    path = Path(name[len("file://"):] if name.startswith("file://") else name)
    path = path if path.is_absolute() else urdf.parent / path
    if not path.is_file():
        sys.exit(f"Can't find the mesh {path}")
    return path


def numbers(text: str, default: list) -> np.ndarray:
    return np.array([float(value) for value in text.split()] if text else default)


def gazebo_colors(robot: ET.Element) -> dict:
    """Colors that are only given for Gazebo, as {link name: 'r g b a'}."""
    colors = {}
    for element in robot.findall("gazebo[@reference]"):
        diffuse = element.find(".//material/diffuse")
        if diffuse is not None and diffuse.text:
            colors[element.get("reference")] = diffuse.text.strip()
    return colors


def load_mesh(element: ET.Element, urdf: Path) -> trimesh.Trimesh:
    """Load the mesh of a visual or collision element, in meters, in one piece and in the frame of its link."""
    mesh_element = element.find("geometry/mesh")
    scene = trimesh.load(find_file(mesh_element.get("filename"), urdf), force="scene")
    if scene.units is not None:
        scene = scene.convert_units("meters")
    mesh = scene.to_geometry()

    origin = element.find("origin")
    transform = np.eye(4)
    if origin is not None:
        transform[:3, :3] = Rotation.from_euler("xyz", numbers(origin.get("rpy"), [0, 0, 0])).as_matrix()
        transform[:3, 3] = numbers(origin.get("xyz"), [0, 0, 0])
    mesh.apply_scale(numbers(mesh_element.get("scale"), [1, 1, 1]))
    mesh.apply_transform(transform)
    return mesh


def replace_mesh(element: ET.Element, mesh: trimesh.Trimesh, file: Path):
    """Let a visual or collision element use a mesh that load_mesh() made."""
    # Smooth the shading of round parts, but keep sharp edges sharp
    mesh.merge_vertices(merge_tex=True, merge_norm=True)
    mesh = trimesh.graph.smooth_shade(trimesh.Trimesh(mesh.vertices, mesh.faces), angle=np.radians(30))
    file.write_text(trimesh.exchange.obj.export_obj(mesh, include_normals=True, include_color=False, include_texture=False))

    element.find("geometry/mesh").attrib = {"filename": str(file)}
    if element.find("origin") is not None:
        element.remove(element.find("origin"))


def clean_meshes(urdf: Path, folder: Path) -> Path:
    """Write a copy of the URDF whose meshes are in meters, in one piece and in the frame of their link."""
    tree = ET.parse(urdf)
    robot = tree.getroot()
    colors = gazebo_colors(robot)

    for link in robot.findall("link"):
        name = link.get("name")
        for i, collision in enumerate(link.findall("collision")):
            if collision.find("geometry/mesh") is not None:
                replace_mesh(collision, load_mesh(collision, urdf), folder / f"{name}_collision_{i}.obj")

        for i, visual in enumerate(link.findall("visual")):

            # Colors: from the URDF, else from Gazebo, else from the mesh
            color = colors.get(name)
            if visual.find("geometry/mesh") is not None:
                mesh = load_mesh(visual, urdf)
                if color is None and getattr(mesh.visual, "kind", None) is not None:
                    rgba = np.asarray(mesh.visual.to_color().vertex_colors, dtype=float).reshape(-1, 4).mean(axis=0) / 255.0
                    color = " ".join(f"{value:.3f}" for value in rgba)
                replace_mesh(visual, mesh, folder / f"{name}_{i}.obj")

            if visual.find("material") is None and color is not None:
                material = ET.SubElement(visual, "material", name=f"{name}_color")
                ET.SubElement(material, "color", rgba=color)

    result = folder / f"{robot.get('name')}.urdf"
    tree.write(result)
    return result


def main():
    urdf = Path(args.urdf).resolve()
    target = ROBOTS_FOLDER / args.name

    with tempfile.TemporaryDirectory() as folder:
        folder = Path(folder)
        config = URDFImporterConfig(
            urdf_path=str(clean_meshes(urdf, folder)),
            usd_path=str(folder / "usd"),
            merge_fixed_joints=True,  # parts that can't move become one body, their frames stay
            decimate_meshes=True,
            mesh_decimation_max_mean_error_mm=args.accuracy,
            openpbr=False,
            fix_base=args.fixed_base,
            robot_type="Manipulator" if args.fixed_base else "Wheeled",
            run_multi_physics_conversion=False,
        )
        usd = Path(URDFImporter(config).import_urdf())

        # Load the physics without having to choose them first
        stage = Usd.Stage.Open(str(usd))
        stage.GetDefaultPrim().GetVariantSet("Physics").SetVariantSelection("physx")
        stage.GetRootLayer().Save()

        # Forget the temporary folder
        for file in usd.parent.rglob("*.usda"):
            layer = Sdf.Layer.FindOrOpen(str(file))
            layer.documentation = ""
            layer.Save()

        shutil.rmtree(target, ignore_errors=True)
        shutil.copytree(usd.parent, target)

    # Say what the configuration of the robot needs
    stage = Usd.Stage.Open(str(target / usd.name))
    robot = stage.GetDefaultPrim()
    geometry = robot.GetChild("Geometry")
    links = [prim for prim in Usd.PrimRange(geometry) if prim != geometry and prim.GetTypeName() == "Xform" and not prim.IsInstance()]
    joints = [prim for prim in Usd.PrimRange(robot) if prim.IsA(UsdPhysics.RevoluteJoint) or prim.IsA(UsdPhysics.PrismaticJoint)]
    print(f"Imported {urdf.name} to {target / usd.name}")
    print(f"Body:   /Geometry/{links[0].GetName()}")
    print(f"Joints: {', '.join(prim.GetName() for prim in joints)}")
    print(f"Frames: {', '.join(prim.GetName() for prim in links)}")
    simulation_app.close()


if __name__ == "__main__":
    main()
