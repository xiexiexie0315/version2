"""Construct an inspection world using the shared sentry assembly."""
from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from xmacro.xmacro4sdf import XMLMacro4sdf


def build_world(description_share, simulation_share, destination):
    # Keep the description_share argument for existing launch callers.
    assembly = Path(get_package_share_directory("pb2025_robot_description")) / (
        "resource/xmacro/HNU_sentry.sdf.xmacro")
    xmacro = XMLMacro4sdf()
    xmacro.set_xml_file(str(assembly))
    xmacro.generate({"robot_name": "hnu2027_sentry"})
    model = ET.fromstring(xmacro.to_string()).find("model")
    world_tree = ET.parse(Path(simulation_share) /
        "resource/worlds/original_model_debug.sdf")
    world = world_tree.getroot().find("world")
    world.set("name", "coordinator_sim")
    for include in list(world.findall("include")):
        world.remove(include)
    ET.SubElement(model, "pose").text = "0 0 0.01 0 0 0"
    world.append(model)
    ET.indent(world_tree, space="  ")
    world_tree.write(destination, encoding="utf-8", xml_declaration=True)
    return str(destination)
