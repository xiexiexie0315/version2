"""Inspect the shared sentry assembly in an open Gazebo world."""
import os
import tempfile
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from xmacro.xmacro4sdf import XMLMacro4sdf


def launch_model(context):
    share = get_package_share_directory("hnu2027_sentry_simulation")
    description = get_package_share_directory("pb2025_robot_description")
    xmacro = XMLMacro4sdf()
    xmacro.set_xml_file(os.path.join(description, "resource", "xmacro", "HNU_sentry.sdf.xmacro"))
    xmacro.generate({"robot_name": "hnu2027_sentry"})
    model = ET.fromstring(xmacro.to_string()).find("model")
    ET.SubElement(model, "pose").text = "0 0 0.01 0 0 0"
    world = ET.parse(os.path.join(share, "resource", "worlds", "original_model_debug.sdf"))
    world.getroot().find("world").append(model)
    directory = tempfile.mkdtemp(prefix="sentry_model_debug_")
    path = os.path.join(directory, "world.sdf")
    world.write(path, encoding="utf-8", xml_declaration=True)
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, "launch", "gazebo.launch.py")),
        launch_arguments={"world_sdf_path": path}.items(),
    )]


def generate_launch_description():
    return LaunchDescription([OpaqueFunction(function=launch_model)])
