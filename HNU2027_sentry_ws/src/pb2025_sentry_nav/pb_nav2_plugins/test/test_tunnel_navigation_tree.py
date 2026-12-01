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

"""Load the real Nav2 BT navigator; only planner/follower endpoints are test peers."""
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import threading
import time

from ament_index_python.packages import get_package_share_directory, get_package_prefix
import rclpy
from rclpy.action import ActionServer, ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from geometry_msgs.msg import PoseStamped, TransformStamped
from lifecycle_msgs.srv import ChangeState
from nav2_msgs.action import ComputePathToPose, FollowPath, NavigateToPose
from nav2_msgs.srv import ClearEntireCostmap
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster
import yaml


def test_real_nav2_tree_rejects_a_detour_before_following():
    rclpy.init()
    node = rclpy.create_node("nav_tree_peers", namespace="nav_tree_test")
    group = ReentrantCallbackGroup()
    outside = [False]
    followed = []
    broadcaster = StaticTransformBroadcaster(node)
    transform = TransformStamped()
    transform.header.frame_id = "map"
    transform.child_frame_id = "upper_platform_fake"
    transform.transform.translation.x = -3.25
    transform.transform.translation.y = 3.5
    transform.transform.rotation.w = 1.0
    transform.header.stamp = node.get_clock().now().to_msg()
    broadcaster.sendTransform(transform)

    def compute(handle):
        result = ComputePathToPose.Result()
        result.path.header.frame_id = "map"
        points = [(-3.25, 3.5), (-2.5, 6.0 if outside[0] else 3.5), (-1.75, 3.5)]
        for x, y in points:
            pose = PoseStamped()
            pose.header.frame_id = "map"
            pose.pose.position.x, pose.pose.position.y = x, y
            pose.pose.orientation.w = 1.0
            result.path.poses.append(pose)
        handle.succeed()
        return result

    def follow(handle):
        followed.append(handle.request.path)
        handle.succeed()
        return FollowPath.Result()

    planner = ActionServer(
        node,
        ComputePathToPose,
        "compute_path_to_pose",
        execute_callback=compute,
        callback_group=group,
    )
    follower = ActionServer(
        node, FollowPath, "follow_path", execute_callback=follow, callback_group=group
    )
    services = [
        node.create_service(
            ClearEntireCostmap,
            which + "/clear_entirely_" + which,
            lambda request, response: response,
            callback_group=group,
        )
        for which in ("global_costmap", "local_costmap")
    ]
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    share = Path(get_package_share_directory("pb2025_nav_bringup"))
    params = yaml.safe_load((share / "config/simulation/nav2_params.yaml").read_text())
    config = params["bt_navigator"]["ros__parameters"]
    config["use_sim_time"] = False
    tree = str(share / "behavior_trees/navigate_to_pose_tunnel.xml")
    config["default_nav_to_pose_bt_xml"] = tree
    config["default_nav_through_poses_bt_xml"] = tree
    process = None
    with tempfile.TemporaryDirectory(prefix="pb_nav2_tree_") as directory:
        path = Path(directory)
        (path / "params.yaml").write_text(
            yaml.safe_dump({"/nav_tree_test/bt_navigator": {"ros__parameters": config}})
        )
        log = (path / "navigator.log").open("w")
        try:
            executable = Path(get_package_prefix("nav2_bt_navigator")) / (
                "lib/nav2_bt_navigator/bt_navigator"
            )
            process = subprocess.Popen(
                [
                    str(executable),
                    "--ros-args",
                    "-r",
                    "__ns:=/nav_tree_test",
                    "--params-file",
                    str(path / "params.yaml"),
                ],
                stdout=log,
                stderr=subprocess.STDOUT,
                start_new_session=True,
            )

            def wait(future, timeout=15):
                end = time.monotonic() + timeout
                while time.monotonic() < end:
                    assert process.poll() is None, (path / "navigator.log").read_text()
                    if future.done():
                        return future.result()
                    time.sleep(0.02)
                raise AssertionError((path / "navigator.log").read_text())

            lifecycle = node.create_client(
                ChangeState, "bt_navigator/change_state", callback_group=group
            )
            assert lifecycle.wait_for_service(timeout_sec=10), (
                path / "navigator.log"
            ).read_text()
            for transition in (1, 3):
                request = ChangeState.Request()
                request.transition.id = transition
                assert wait(lifecycle.call_async(request)).success, (
                    path / "navigator.log"
                ).read_text()
            client = ActionClient(
                node, NavigateToPose, "navigate_to_pose", callback_group=group
            )
            assert client.wait_for_server(timeout_sec=5)
            goal = NavigateToPose.Goal()
            goal.pose.header.frame_id = "map"
            goal.pose.pose.position.x = -1.75
            goal.pose.pose.position.y = 3.5
            goal.pose.pose.orientation.w = 1.0
            goal.behavior_tree = tree
            handle = wait(client.send_goal_async(goal))
            assert handle.accepted
            result = wait(handle.get_result_async())
            assert result.status == 4, (result, (path / "navigator.log").read_text())
            assert followed
            count = len(followed)
            outside[0] = True
            handle = wait(client.send_goal_async(goal))
            result = wait(handle.get_result_async())
            assert result.status == 6, (result, (path / "navigator.log").read_text())
            assert len(followed) == count, "Detour was passed to FollowPath"
        finally:
            if process is not None and process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
                try:
                    process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait()
            log.close()
            planner.destroy()
            follower.destroy()
            executor.shutdown(timeout_sec=3)
            thread.join(timeout=3)
            node.destroy_node()
            rclpy.shutdown()
