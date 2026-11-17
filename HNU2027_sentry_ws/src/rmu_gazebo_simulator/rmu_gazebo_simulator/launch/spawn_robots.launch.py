# Copyright 2025 Lihan Chen
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import os
import xml.etree.ElementTree as ET

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import ReplaceString
from sdformat_tools.urdf_generator import UrdfGenerator
from xmacro.xmacro4sdf import XMLMacro4sdf


def hnu_sdf(name, standard_sdf):
    share = get_package_share_directory("hnu2027_sentry_description")
    sdf = ET.parse(os.path.join(
        share, "resource", "models", "hnu2027_sentry", "model.sdf"
    )).getroot()
    model = sdf.find("model")
    model.set("name", name)
    pose = model.find("pose")
    if pose is not None:
        model.remove(pose)
    for topic in model.findall("plugin/topic"):
        topic.text = topic.text.replace("/model/hnu2027_sentry/", f"/model/{name}/")
    mid360 = model.find("link[@name='mid360']")
    sensors = ET.fromstring(standard_sdf).findall(".//link[@name='front_mid360']/sensor")
    if len(sensors) != 2:
        raise ValueError("Expected MID360 lidar and IMU from the RMU XMacro")
    for sensor in sensors:
        sensor.find("ignition_frame_id").text = "mid360"
        mid360.append(sensor)
    drive = ET.SubElement(model, "plugin", {
        "filename": "ignition-gazebo-velocity-control-system",
        "name": "ignition::gazebo::systems::VelocityControl",
    })
    ET.SubElement(drive, "topic").text = f"/model/{name}/cmd_vel/velocity_control"
    watchdog = ET.SubElement(model, "plugin", {
        "filename": "libDriveWatchdog.so", "name": "rmoss_gz_plugins::DriveWatchdog",
    })
    ET.SubElement(watchdog, "topic").text = f"/model/{name}/cmd_vel"
    odometry = ET.SubElement(model, "plugin", {
        "filename": "ignition-gazebo-odometry-publisher-system",
        "name": "ignition::gazebo::systems::OdometryPublisher",
    })
    for key, value in {
        "odom_frame": "odom", "robot_base_frame": "chassis",
        "dimensions": "3", "odom_publish_frequency": "50",
        "odom_topic": f"/model/{name}/odometry", "xyz_offset": "0 0 0.143",
    }.items():
        ET.SubElement(odometry, key).text = value
    return ET.tostring(sdf, encoding="unicode")


def spawn_robots(context):
    # Map fully qualified names to relative ones so the node's namespace can be prepended.
    # In case of the transforms (tf), currently, there doesn't seem to be a better alternative
    # https://github.com/ros/geometry2/issues/32
    # https://github.com/ros/robot_state_publisher/pull/30
    # TODO(orduno) Substitute with `PushNodeRemapping`
    #              https://github.com/ros2/launch_ros/issues/56
    remappings = [("/tf", "tf"), ("/tf_static", "tf_static")]

    pkg_simulator = get_package_share_directory("rmu_gazebo_simulator")
    pkg_pb2025_robot_description = get_package_share_directory(
        "pb2025_robot_description"
    )

    robot_xmacro_path = os.path.join(
        pkg_pb2025_robot_description,
        "resource",
        "xmacro",
        "simulation_robot.sdf.xmacro",
    )

    # Get spawn robot init pose
    gz_world_path = LaunchConfiguration("gz_world_path").perform(context) or os.path.join(
        pkg_simulator, "config", "gz_world.yaml"
    )
    with open(gz_world_path) as file:
        config = yaml.safe_load(file)
        selected_world = LaunchConfiguration("world").perform(context) or config["world"]
        robots = config["robots"][selected_world]
    world_name = LaunchConfiguration("world_name").perform(context) or ET.parse(
        os.path.join(pkg_simulator, "resource", "worlds", f"{selected_world}_world.sdf")
    ).getroot().find("world").attrib["name"]

    xmacro = XMLMacro4sdf()
    xmacro.set_xml_file(robot_xmacro_path)

    actions = []

    for robot in robots:
        # Generate SDF from xmacro
        xmacro.generate({"global_initial_color": robot["color"]})
        robot_xml = xmacro.to_string()
        robot_type = robot.get("type", "rmua19")
        if robot_type not in ("rmua19", "hnu2027_sentry"):
            raise ValueError(f"Unsupported robot type: {robot_type}")
        is_hnu = robot_type == "hnu2027_sentry"
        if is_hnu:
            robot_xml = hnu_sdf(robot["name"], robot_xml)
        bridge_config = os.path.join(
            pkg_simulator, "config", "ros_gz_bridge_hnu2027.yaml" if is_hnu else "ros_gz_bridge.yaml"
        )
        robot_config = os.path.join(
            pkg_simulator, "config", "base_params_hnu2027.yaml" if is_hnu else "base_params.yaml"
        )

        # Generate URDF from SDF
        urdf_generator = UrdfGenerator()
        urdf_generator.parse_from_sdf_string(robot_xml)
        robot_urdf_xml = urdf_generator.to_string()

        # replace the <robot_name> in the bridge config file
        aft_replace_ros_bridge_params = ReplaceString(
            source_file=bridge_config,
            replacements={"<robot_name>": robot["name"], "<world_name>": world_name},
        )

        spawn_robot = Node(
            package="ros_gz_sim",
            executable="create",
            arguments=[
                "-world",
                world_name,
                "-string",
                robot_xml,
                "-name",
                robot["name"],
                "-allow_renaming",
                "false",
                "-x",
                robot["x_pose"],
                "-y",
                robot["y_pose"],
                "-z",
                robot["z_pose"],
                "-Y",
                robot["yaw"],
            ],
        )

        robot_base = Node(
            package="rmoss_gz_base",
            executable="hnu2027_robot_base" if is_hnu else "rmua19_robot_base",
            namespace=robot["name"],
            parameters=[robot_config, {"robot_name": robot["name"], "world_name": world_name}],
        )

        robot_state_publisher = Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            namespace=robot["name"],
            remappings=remappings,
            parameters=[
                {
                    "use_sim_time": True,
                    "robot_description": robot_urdf_xml,
                }
            ],
        )

        robot_ign_bridge = Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            namespace=robot["name"],
            parameters=[{"config_file": aft_replace_ros_bridge_params}],
        )

        # Execute service call after spawning robots
        # https://gazebosim.org/api/gazebo/6.9/levels.html#Runtime-performers
        set_performer_service = ExecuteProcess(
            cmd=[
                "ign",
                "service",
                "-s",
                f"/world/{world_name}/level/set_performer",
                "--reqtype",
                "ignition.msgs.StringMsg",
                "--reptype",
                "ignition.msgs.Boolean",
                "--timeout",
                "2000",
                "--req",
                f'data: "{robot["name"]}"',
            ],
            output="screen",
        )

        if not is_hnu:
            actions.append(RegisterEventHandler(OnProcessExit(
                target_action=spawn_robot,
                on_exit=lambda event, context, service=set_performer_service:
                    [service] if event.returncode == 0 else [],
            )))
        actions.extend([spawn_robot, robot_base, robot_state_publisher, robot_ign_bridge])

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("gz_world_path", default_value=""),
        DeclareLaunchArgument("world", default_value=""),
        DeclareLaunchArgument("world_name", default_value=""),
        OpaqueFunction(function=spawn_robots),
    ])
