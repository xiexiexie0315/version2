"""Check the shared assembly's CAD frames, sensor modules and instance topics."""
from pathlib import Path
import xml.etree.ElementTree as ET

import pytest
from ament_index_python.packages import get_package_share_directory
from sdformat_tools.urdf_generator import UrdfGenerator
from xmacro.xmacro4sdf import XMLMacro4sdf


def assembly(name="HNU_sentry", instance="HNU_sentry"):
    source = Path(get_package_share_directory("pb2025_robot_description")) / (
        "resource/xmacro/" + name + ".sdf.xmacro")
    xmacro = XMLMacro4sdf()
    xmacro.set_xml_file(str(source))
    xmacro.generate({"robot_name": instance})
    return xmacro.to_string()


def test_cad_mounts_and_joint_axes_survive_sdf_to_urdf():
    converter = UrdfGenerator()
    converter.parse_from_sdf_string(assembly())
    robot = ET.fromstring(converter.to_string())
    joints = {j.find("child").get("link"): j for j in robot.findall("joint")}
    expected = {
        "chassis": ("base_footprint", [0, 0, 0.05385127664]),
        "upper_platform": ("chassis", [0, 0, 0.04]),
        "fold_carrier": ("upper_platform", [-0.00064, 0.096, 0.047]),
        "small_yaw_link": ("fold_carrier", [-0.1231492913, -0.1278307784, 0.00023001281]),
        "pitch_link": ("small_yaw_link", [-0.00022955492, -0.07492885776, 0.04112923023]),
        "front_mid360": ("upper_platform", [0.01586114187, -0.1283388413, 0.1009865267]),
        "front_industrial_camera": ("pitch_link", [-0.0441127891, 0.1354805213, 0.02698703713]),
        "front_industrial_camera_optical_frame": ("front_industrial_camera", [0, 0, 0]),
    }
    for child, (parent, xyz) in expected.items():
        assert joints[child].find("parent").get("link") == parent
        assert [float(v) for v in joints[child].find("origin").get("xyz").split()] == pytest.approx(xyz, abs=1e-7)
    fold = joints["fold_carrier"]
    assert [float(v) for v in fold.find("origin").get("rpy").split()] == pytest.approx(
        [-1.570751438, -0.006699900125, 0.006699900096], abs=1e-7)
    assert [float(v) for v in fold.find("axis").get("xyz").split()] == pytest.approx(
        [0.99997756, 0.00669985, 0], abs=1e-7)


def test_instances_have_independent_control_topics_and_common_sensors():
    for instance in ["sentry_a", "sentry_b"]:
        model = ET.fromstring(assembly(instance=instance)).find("model")
        assert model.get("name") == instance
        links = model.findall("link")
        assert len({link.get("name") for link in links}) == len(links)
        assert model.find("link[@name='front_mid360']/sensor[@type='gpu_lidar']") is not None
        assert model.find("link[@name='front_mid360']/sensor[@type='imu']") is not None
        assert model.find("link[@name='front_industrial_camera']/sensor[@type='camera']") is not None
        topics = [t.text for p in model.findall("plugin")
                  for t in p.findall("topic")]
        assert all(topic.startswith("/model/" + instance + "/") for topic in topics)
        odometry = model.find("plugin[@name='ignition::gazebo::systems::OdometryPublisher']")
        assert odometry.findtext("odom_topic") == "/" + instance + "/odometry"
        feedback = model.find("plugin[@name='ignition::gazebo::systems::JointStatePublisher']")
        assert feedback.find("topic") is None
        assert model.find("link[@name='front_rplidar_a2']/sensor[@name='front_rplidar_a2']") is not None
        for name in ["chassis", "upper_platform", "fold_carrier", "small_yaw_link", "pitch_link"]:
            link = model.find("link[@name='" + name + "']")
            assert link.find("collision") is not None
            assert float(link.findtext("inertial/mass")) > 0


def test_standard_camera_module_keeps_existing_names():
    model = ET.fromstring(assembly(name="simulation_robot")).find("model")
    assert model.find("link[@name='front_mid360']/sensor[@name='front_mid360_lidar']") is not None
    camera = model.find("link[@name='front_industrial_camera']/sensor[@name='front_industrial_camera']")
    assert camera is not None
    assert camera.findtext("camera/optical_frame_id") == "front_industrial_camera_optical_frame"
