"""
| File: ros2_camera.py
| License: BSD-3-Clause
| Description: Lets Isaac Sim publish the images of a camera with ROS 2.
"""
__all__ = ["publish_camera"]

# Import the replicator core module used for writing graphical data to ROS 2
import omni
import omni.graph.core as og
import omni.replicator.core as rep
from isaacsim.ros2.core import read_camera_info


def publish_camera(data: dict, namespace: str, frame: str) -> list:
    """
    Start to publish the color image of a camera, its calibration and, if it measures it, the depth image. Isaac Sim moves
    the images from the graphics card to ROS 2 in a separate thread, so this doesn't block the simulation.

    Args:
        data (dict): The state of a MonocularCamera.
        namespace (str): Put in front of the names of the topics, which start with the name of the camera.
        frame (str): The name of the frame of the camera.

    Returns:
        list: The writers that publish the images.
    """
    # List all the available writers: print(rep.writers.WriterRegistry._writers)
    render_prod_path = data["camera"]._render_product_path
    writers = []

    def add_writer(name: str, topic: str, **parameters):
        writer = rep.writers.get(name)
        writer.initialize(nodeNamespace=namespace, topicName=f"{data['camera_name']}/{topic}", frameId=frame, queueSize=1, **parameters)
        writer.attach([render_prod_path])
        writers.append(writer)

    add_writer("LdrColorSDROS2PublishImage", "color/image_raw")
    if "depth" in data:
        add_writer("DistanceToImagePlaneSDROS2PublishImage", "depth")

    camera_info, _ = read_camera_info(render_product_path=render_prod_path)
    add_writer(
        "ROS2PublishCameraInfo", "color/camera_info",
        width=camera_info.width,
        height=camera_info.height,
        projectionType=camera_info.distortion_model,
        k=camera_info.k.reshape([1, 9]),
        r=camera_info.r.reshape([1, 9]),
        p=camera_info.p.reshape([1, 12]),
        physicalDistortionModel=camera_info.distortion_model,
        physicalDistortionCoefficients=camera_info.d,
    )

    # Set step input of the Isaac Simulation Gate nodes upstream of ROS publishers to control their execution rate
    gate_path = omni.syntheticdata.SyntheticData._get_node_path("PostProcessDispatch" + "IsaacSimulationGate", render_prod_path)
    og.Controller.attribute(gate_path + ".inputs:step").set(int(60 / data["frequency"]))
    return writers
