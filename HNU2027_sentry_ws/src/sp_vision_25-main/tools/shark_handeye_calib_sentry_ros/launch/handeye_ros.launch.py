"""Optional orchestration only. Uses existing bridge without modifying its package."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def start(context):
    root = Path(__file__).resolve().parents[1]
    capture = root / "build" / "capture_handeye"
    if not capture.is_file():
        raise RuntimeError("Build capture_handeye in this directory before launching")
    topic = LaunchConfiguration("pose_topic").perform(context)
    output = LaunchConfiguration("output_folder").perform(context)
    actions = []
    if LaunchConfiguration("start_bridge").perform(context).lower() == "true":
        params = LaunchConfiguration("bridge_params").perform(context)
        if not params:
            params = str(Path(get_package_share_directory("standard_robot_pp_ros2")) /
                         "config" / "standard_robot_pp_ros2.yaml")
        actions.append(Node(
            package="standard_robot_pp_ros2",
            executable="standard_robot_pp_ros2_node",
            name="standard_robot_pp_ros2",
            parameters=[params, {"use_sim_time": False}],
            output="screen",
        ))
    actions.append(ExecuteProcess(
        cmd=[str(capture), "--pose-topic=" + topic, "--output-folder=" + output],
        cwd=str(root), output="screen",
    ))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("start_bridge", default_value="false",
                              description="Start existing bridge only when it is not already running"),
        DeclareLaunchArgument("bridge_params", default_value=""),
        DeclareLaunchArgument("pose_topic", default_value="/serial/auto_aim"),
        DeclareLaunchArgument("output_folder", default_value="assets/handeye_ros_session_01"),
        OpaqueFunction(function=start),
    ])
