"""Start the HNU mission and competition decision server on an existing ROS stack."""

import os

from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    autonomy = share("hnu2027_tunnel_traversal")
    behavior = share("pb2025_sentry_behavior")
    use_sim_time = LaunchConfiguration("use_sim_time")
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument(
            "tunnel_params", default_value=os.path.join(autonomy, "config", "tunnel_traversal_params.yaml")
        ),
        DeclareLaunchArgument(
            "decision_params", default_value=os.path.join(behavior, "params", "point_task.yaml")
        ),
        Node(
            package="hnu2027_tunnel_traversal",
            executable="tunnel_traversal_server",
            output="screen",
            parameters=[
                LaunchConfiguration("tunnel_params"),
                {
                    "use_sim_time": ParameterValue(use_sim_time, value_type=bool),
                    "enable_legacy_mission_goal": False,
                },
            ],
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                behavior, "launch", "pb2025_sentry_behavior_launch.py"
            )),
            launch_arguments={
                "params_file": LaunchConfiguration("decision_params"),
                "use_sim_time": use_sim_time,
                "start_default_client": "false",
            }.items(),
        ),
    ])
