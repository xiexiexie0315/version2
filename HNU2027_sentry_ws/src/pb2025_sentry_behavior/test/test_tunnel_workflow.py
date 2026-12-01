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

"""Exercise the installed PB server and real XML against isolated ROS test peers."""
import json
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import threading
import time

import pytest
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile
from ament_index_python.packages import get_package_share_directory, get_package_prefix
from btcpp_ros2_interfaces.action import ExecuteTree
from btcpp_ros2_interfaces.msg import NodeStatus
from nav2_msgs.action import NavigateToPose
from nav2_msgs.msg import SpeedLimit
from pb_rm_interfaces.msg import TunnelGateState
from pb_rm_interfaces.srv import SetTunnelGate
from rmoss_interfaces.msg import FoldCmd, FoldState
from geometry_msgs.msg import Twist
from action_msgs.srv import CancelGoal
import yaml


@pytest.mark.parametrize(
    "case",
    [
        "success",
        "bypass",
        "cross_abort",
        "return_abort",
        "entry_abort",
        "fold_fault",
        "gate_not_applied",
        "unfold_fault",
        "cancel",
        "nav_canceled",
        "gate_stale_revision",
        "fold_stale_feedback",
        "launch",
    ],
)
def test_workflow(case):
    rclpy.init()
    namespace = "tunnel_test_" + case
    node = rclpy.create_node("peers_" + case, namespace=namespace)
    group = ReentrantCallbackGroup()
    events = []
    navigation = []
    limits = []
    posture = [FoldState.UNFOLDED, 0]
    gates = {}
    callbacks = []
    lock = threading.Lock()
    qos = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    fold_pub = node.create_publisher(FoldState, "robot_base/fold_state", qos)

    def fold_command(message):
        events.append(("fold", message.command))
        state = (
            FoldState.FOLDED if message.command == FoldCmd.FOLD else FoldState.UNFOLDED
        )
        if (case == "fold_fault" and message.command == FoldCmd.FOLD) or (
            case == "unfold_fault" and message.command == FoldCmd.UNFOLD
        ):
            state = FoldState.FAULT
        posture[:] = [
            state,
            (message.tid - 1) % 256 if case == "fold_stale_feedback" else message.tid,
        ]

    callbacks.append(
        node.create_subscription(FoldCmd, "robot_base/fold_cmd", fold_command, 10)
    )
    callbacks.append(
        node.create_subscription(
            SpeedLimit, "speed_limit", lambda m: limits.append(m.speed_limit), 10
        )
    )
    stops = []
    callbacks.append(
        node.create_subscription(
            Twist, "cmd_vel_nav2_result", lambda m: stops.append(m), 10
        )
    )
    pubs = {}
    for which in ("global_costmap", "local_costmap"):
        pubs[which] = node.create_publisher(
            TunnelGateState, which + "/tunnel_gate/state", qos
        )

        def gate_request(request, response, which=which):
            with lock:
                key = (which, request.tunnel_id)
                revision = gates.get(key, (False, 0, 0))[1] + 1
                gates[key] = (request.open, revision, time.monotonic() + 0.12)
                events.append(("gate", which, request.tunnel_id, request.open))
            response.accepted = True
            response.revision = revision
            return response

        callbacks.append(
            node.create_service(
                SetTunnelGate,
                which + "/tunnel_gate/set_state",
                gate_request,
                callback_group=group,
            )
        )

    def publish():
        state = FoldState()
        state.state, state.tid = posture
        state.position = 1.57079633 if state.state == FoldState.FOLDED else 0.0
        state.velocity = 0.0
        state.error_code = (
            state.MOTION_TIMEOUT if state.state == state.FAULT else state.ERROR_NONE
        )
        state.stamp = node.get_clock().now().to_msg()
        fold_pub.publish(state)
        with lock:
            for (which, tunnel), (opened, revision, ready) in gates.items():
                msg = TunnelGateState()
                msg.tunnel_id = tunnel
                msg.open = opened
                msg.requested_open = opened
                msg.requested_revision = revision
                msg.applied_revision = revision
                msg.transform_valid = True
                msg.applied = time.monotonic() >= ready
                if case == "gate_not_applied" and which == "local_costmap" and opened:
                    msg.applied = False
                if (
                    case == "gate_stale_revision"
                    and which == "local_costmap"
                    and opened
                ):
                    msg.applied_revision = revision - 1
                pubs[which].publish(msg)

    timer = node.create_timer(0.025, publish, callback_group=group)

    nav_cancel = node.create_client(
        CancelGoal, "navigate_to_pose/_action/cancel_goal", callback_group=group
    )

    def navigate(handle):
        with lock:
            index = len(navigation)
            navigation.append(handle.request)
            events.append(("nav", index))
        if case == "nav_canceled" and index == 1:
            request = CancelGoal.Request()
            request.goal_info.goal_id = handle.goal_id
            nav_cancel.call_async(request)
        deadline = time.monotonic() + (8 if case == "cancel" and index == 1 else 0.15)
        while time.monotonic() < deadline:
            if handle.is_cancel_requested:
                handle.canceled()
                return NavigateToPose.Result()
            feedback = NavigateToPose.Feedback()
            feedback.distance_remaining = 0.1
            handle.publish_feedback(feedback)
            time.sleep(0.025)
        fail = (
            (case in ("cross_abort", "return_abort") and index == 1)
            or (case == "return_abort" and index == 2)
            or (case == "entry_abort" and index == 0)
        )
        if fail:
            handle.abort()
        else:
            handle.succeed()
        return NavigateToPose.Result()

    nav_server = ActionServer(
        node,
        NavigateToPose,
        "navigate_to_pose",
        execute_callback=navigate,
        cancel_callback=lambda _: CancelResponse.ACCEPT,
        callback_group=group,
    )
    client = ActionClient(
        node, ExecuteTree, "pb2025_sentry_behavior", callback_group=group
    )
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()

    share = Path(get_package_share_directory("pb2025_nav_bringup"))
    config = yaml.safe_load((share / "config/simulation/nav2_params.yaml").read_text())
    params = config["pb2025_sentry_behavior_server"]["ros__parameters"]
    params["use_sim_time"] = False
    params["tick_frequency"] = 50
    params["groot2_port"] = 1787
    params["navigation_task"]["use_tunnel"] = case != "bypass"
    params["tunnel_navigation"]["fold_timeout"] = 1.0
    params["tunnel_navigation"]["gate_timeout"] = 0.8
    if case != "launch":
        params["tunnel_navigation"]["behavior_tree"] = str(
            share / "behavior_trees/navigate_to_pose_tunnel.xml"
        )
    process = None
    with tempfile.TemporaryDirectory(prefix="pb_tunnel_workflow_") as directory:
        path = Path(directory)
        data = (
            config
            if case == "launch"
            else {
                "/"
                + namespace
                + "/pb2025_sentry_behavior_server": {"ros__parameters": params}
            }
        )
        (path / "params.yaml").write_text(yaml.safe_dump(data))
        log = (path / "server.log").open("w")
        try:
            executable = Path(get_package_prefix("pb2025_sentry_behavior")) / (
                "lib/pb2025_sentry_behavior/pb2025_sentry_behavior_server"
            )
            command = [
                str(executable),
                "--ros-args",
                "-r",
                "__ns:=/" + namespace,
                "-r",
                "__node:=pb2025_sentry_behavior_server",
                "--params-file",
                str(path / "params.yaml"),
            ]
            if case == "launch":
                command = [
                    "ros2",
                    "launch",
                    "pb2025_sentry_behavior",
                    "pb2025_sentry_behavior_launch.py",
                    "namespace:=" + namespace,
                    "params_file:=" + str(path / "params.yaml"),
                    "use_sim_time:=false",
                    "start_default_client:=false",
                ]
            process = subprocess.Popen(
                command, stdout=log, stderr=subprocess.STDOUT, start_new_session=True
            )

            def wait(predicate, timeout=12):
                end = time.monotonic() + timeout
                while time.monotonic() < end:
                    if predicate():
                        return
                    assert process.poll() is None, (path / "server.log").read_text()
                    time.sleep(0.02)
                raise AssertionError((case, events, (path / "server.log").read_text()))

            assert client.wait_for_server(timeout_sec=10), (
                path / "server.log"
            ).read_text()
            goal = ExecuteTree.Goal()
            goal.target_tree = "rmul_2027"
            future = client.send_goal_async(goal)
            wait(future.done)
            handle = future.result()
            assert handle.accepted
            result = handle.get_result_async()
            if case == "cancel":
                wait(lambda: len(navigation) == 2)
                cancellation = handle.cancel_goal_async()
                wait(cancellation.done)
            wait(result.done)
            actual = result.result()
            good = case in ("success", "bypass", "cross_abort", "launch")
            if case == "cancel":
                assert actual.status == 5
            if case != "cancel":
                assert actual.result.node_status.status == (
                    NodeStatus.SUCCESS if good else NodeStatus.FAILURE
                ), (actual, events, (path / "server.log").read_text())
            assert stops, "No parking command"
            commands = [e[1] for e in events if e[0] == "fold"]
            if case == "bypass":
                assert commands == [] and len(navigation) == 1
                assert limits == []
            elif case == "entry_abort":
                assert commands == [] and len(navigation) == 1
            elif case in ("fold_fault", "fold_stale_feedback"):
                assert commands == [FoldCmd.FOLD] and len(navigation) == 1
                assert not any(e[0] == "gate" and e[3] for e in events)
            elif case in ("gate_not_applied", "gate_stale_revision"):
                assert commands == [FoldCmd.FOLD] and len(navigation) == 1
                assert all(not value[0] for value in gates.values())
            else:
                assert limits and abs(limits[0] - 0.3) < 1e-6
                if good:
                    assert commands == [FoldCmd.FOLD, FoldCmd.UNFOLD]
                    assert limits[-1] == 0.0
                    assert all(not value[0] for value in gates.values())
                    assert len(navigation) == (4 if case == "cross_abort" else 3)
                elif case in ("return_abort", "cancel", "nav_canceled"):
                    assert commands == [FoldCmd.FOLD] and limits[-1] == 0.3
                elif case == "unfold_fault":
                    assert (
                        commands == [FoldCmd.FOLD, FoldCmd.UNFOLD] and limits[-1] == 0.3
                    )
                if case in ("cross_abort", "return_abort"):
                    assert abs(navigation[2].pose.pose.position.x + 3.25) < 1e-6
                if len(navigation) > 1:
                    assert navigation[1].behavior_tree.endswith(
                        "navigate_to_pose_tunnel.xml"
                    )
                if good:
                    assert navigation[-1].behavior_tree == ""
            print(
                json.dumps({"case": case, "events": events, "limits": limits}),
                flush=True,
            )
        finally:
            if process is not None and process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
                try:
                    process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait()
            log.close()
            nav_server.destroy()
            executor.shutdown(timeout_sec=3)
            thread.join(timeout=3)
            node.destroy_node()
            rclpy.shutdown()
