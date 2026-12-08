# Copyright 2026 sp_vision contributors
#
# Licensed under the MIT License. See LICENSE in the package root.

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share_dir = get_package_share_directory("sp_vision")
    config = os.path.join(share_dir, "configs", "standard_mpc.yaml")
    debug = LaunchConfiguration("debug")
    namespace = LaunchConfiguration("namespace")
    log_level = LaunchConfiguration("log_level")
    use_respawn = LaunchConfiguration("use_respawn")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "debug",
                default_value="False",
                description="Run the MPC debug entry instead of the formal entry",
            ),
            DeclareLaunchArgument("namespace", default_value=""),
            DeclareLaunchArgument("log_level", default_value="info"),
            DeclareLaunchArgument("use_respawn", default_value="True"),
            Node(
                package="sp_vision",
                executable="standard_mpc",
                namespace=namespace,
                arguments=[config, "--ros-args", "--log-level", log_level],
                cwd=share_dir,
                output="screen",
                respawn=use_respawn,
                respawn_delay=2.0,
                condition=UnlessCondition(debug),
            ),
            Node(
                package="sp_vision",
                executable="auto_aim_debug_mpc",
                namespace=namespace,
                arguments=[config, "--ros-args", "--log-level", log_level],
                cwd=share_dir,
                output="screen",
                respawn=use_respawn,
                respawn_delay=2.0,
                condition=IfCondition(debug),
            ),
        ]
    )
