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

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def start_referee(context):
    pkg_simulator = get_package_share_directory("rmu_gazebo_simulator")

    referee_config_path = os.path.join(
        pkg_simulator, "config", "referee_system_1v1.yaml"
    )

    world_name = LaunchConfiguration("world_name").perform(context)
    scene = LaunchConfiguration("world").perform(context)
    settings = {}
    if scene:
        with open(os.path.join(pkg_simulator, "config", "gz_world.yaml")) as stream:
            robots = yaml.safe_load(stream)["robots"][scene]
        settings = {
            "robot_names": [robot["name"] for robot in robots],
            "robot_teams": [robot["color"] for robot in robots],
            "use_sim_time": True,
        }

    referee_ign_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        namespace="referee_system",
        arguments=[
            "/referee_system/attack_info@std_msgs/msg/String[ignition.msgs.StringMsg",
            "/referee_system/shoot_info@std_msgs/msg/String[ignition.msgs.StringMsg",
        ],
    )

    referee_ign_pose_bridge = Node(
        package="rmoss_gz_bridge",
        executable="pose_bridge",
        namespace="referee_system",
        parameters=[{"world_name": world_name}],
    )

    referee_ign_rfid_bridge = Node(
        package="rmoss_gz_bridge",
        executable="rfid_bridge",
        namespace="referee_system",
        parameters=[{"world_name": world_name}],
    )

    referee_system = Node(
        package="rmu_gazebo_simulator",
        executable="simple_competition_1v1.py",
        namespace="referee_system",
        parameters=[referee_config_path, settings],
    )

    return [referee_ign_bridge, referee_ign_pose_bridge, referee_ign_rfid_bridge, referee_system]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("world", default_value=""),
        DeclareLaunchArgument("world_name", default_value="default"),
        OpaqueFunction(function=start_referee),
    ])
