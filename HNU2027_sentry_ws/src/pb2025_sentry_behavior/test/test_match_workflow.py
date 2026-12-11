# Copyright 2026 HNU RoboMaster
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

"""Run the installed match XML with isolated referee, navigation and posture peers."""

import os
from pathlib import Path
import signal
import subprocess
import tempfile
import threading
import time

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from btcpp_ros2_interfaces.action import ExecuteTree
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav2_msgs.msg import SpeedLimit
from pb_rm_interfaces.msg import (
    GameStatus,
    RfidStatus,
    GameRobotHP,
    TunnelGateCmd,
    TunnelGateState,
)
import pytest
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile
from rmoss_interfaces.msg import PostureCmd, PostureState
import yaml


class MatchPeers:
    def __init__(self, case, directory, calibrated=True):
        self.case = case
        self.directory = Path(directory)
        self.namespace = "match_test_" + case
        self.node = rclpy.create_node("peers", namespace=self.namespace)
        self.group = ReentrantCallbackGroup()
        self.events = []
        self.navigation = []
        self.goals = []
        self.limits = []
        self.stops = []
        self.command_count = []
        self.state = PostureState()
        self.state.state = PostureState.NORMAL_READY
        self.game = GameStatus()
        self.game.game_progress = GameStatus.PREPARATION
        self.game.stage_remain_time_s = 300
        self.hp = GameRobotHP()
        self.hp.hp_valid_mask = 0x0FF0
        self.hp.blue_7_hp = 400
        self.rfid = RfidStatus()
        self.send_hp = True
        self.send_rfid = True
        qos = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.game_pub = self.node.create_publisher(
            GameStatus, "referee/game_status", 10
        )
        self.hp_pub = self.node.create_publisher(
            GameRobotHP, "referee/all_robot_hp", 10
        )
        self.rfid_pub = self.node.create_publisher(
            RfidStatus, "referee/rfid_status", 10
        )
        self.state_pub = self.node.create_publisher(
            PostureState, "robot_base/posture_state", qos
        )
        self.gates = {}
        self.gate_pubs = {
            which: self.node.create_publisher(
                TunnelGateState, which + "/tunnel_gate/state", qos
            )
            for which in ("global_costmap", "local_costmap")
        }
        self.subs = [
            self.node.create_subscription(
                PostureCmd,
                "robot_base/posture_cmd",
                self.posture,
                10,
                callback_group=self.group,
            ),
            self.node.create_subscription(
                PoseStamped,
                "goal_pose",
                lambda m: self.goals.append(m),
                100,
                callback_group=self.group,
            ),
            self.node.create_subscription(
                SpeedLimit,
                "speed_limit",
                lambda m: self.limits.append(m.speed_limit),
                10,
                callback_group=self.group,
            ),
            self.node.create_subscription(
                Twist,
                "cmd_vel_nav2_result",
                lambda m: self.stops.append(m),
                10,
                callback_group=self.group,
            ),
        ]
        for which in self.gate_pubs:
            self.subs.append(
                self.node.create_subscription(
                    TunnelGateCmd,
                    "tunnel_gate/cmd",
                    lambda m, which=which: self.gate(m, which),
                    10,
                    callback_group=self.group,
                )
            )
        self.nav_server = ActionServer(
            self.node,
            NavigateToPose,
            "navigate_to_pose",
            self.navigate,
            callback_group=self.group,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
        )
        self.client = ActionClient(
            self.node, ExecuteTree, "pb2025_sentry_behavior", callback_group=self.group
        )
        self.timer = self.node.create_timer(
            0.025, self.publish, callback_group=self.group
        )
        self.executor = MultiThreadedExecutor(num_threads=4)
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()
        share = Path(get_package_share_directory("pb2025_nav_bringup"))
        config = yaml.safe_load(
            (share / "config/simulation/nav2_params.yaml").read_text()
        )
        params = config["pb2025_sentry_behavior_server"]["ros__parameters"]
        params["use_sim_time"] = False
        params["tick_frequency"] = 30
        params["groot2_port"] = 1791
        params["navigation_task"]["goal"] = "-1.2;3.5;0.0" if calibrated else ""
        params["navigation_task"]["supply_pose"] = "-4.0;3.5;0.0" if calibrated else ""
        params["match_navigation"]["return"] = {
            "hp_min": 200,
        }
        params["match_navigation"]["recover"] = {
            "hp_min": 350,
        }
        params["tunnel_navigation"]["posture_timeout"] = 1.0
        params["tunnel_navigation"]["gate_timeout"] = 1.0
        params["tunnel_navigation"]["behavior_tree"] = str(
            share / "behavior_trees/navigate_to_pose_tunnel.xml"
        )
        param_path = self.directory / "params.yaml"
        param_path.write_text(
            yaml.safe_dump(
                {
                    "/"
                    + self.namespace
                    + "/pb2025_sentry_behavior_server": {"ros__parameters": params}
                }
            )
        )
        self.log_path = self.directory / "server.log"
        self.log = self.log_path.open("w")
        executable = Path(get_package_prefix("pb2025_sentry_behavior")) / (
            "lib/pb2025_sentry_behavior/pb2025_sentry_behavior_server"
        )
        self.process = subprocess.Popen(
            [
                str(executable),
                "--ros-args",
                "-r",
                "__ns:=/" + self.namespace,
                "-r",
                "__node:=pb2025_sentry_behavior_server",
                "--params-file",
                str(param_path),
            ],
            stdout=self.log,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )
        self.handle = None

    def publish(self):
        self.game_pub.publish(self.game)
        if self.send_hp:
            self.hp_pub.publish(self.hp)
        if self.send_rfid:
            self.rfid_pub.publish(self.rfid)
        self.state.stamp = self.node.get_clock().now().to_msg()
        self.state_pub.publish(self.state)
        for (which, _), message in list(self.gates.items()):
            self.gate_pubs[which].publish(message)

    def gate(self, request, which):
        key = (which, request.tunnel_id)
        old = self.gates.get(key)
        if old and old.request_id == request.request_id:
            return
        msg = TunnelGateState()
        msg.tunnel_id = request.tunnel_id
        msg.request_id = request.request_id
        msg.applied_request_id = request.request_id
        msg.accepted = True
        msg.open = request.open
        msg.requested_open = request.open
        msg.requested_revision = 1 if old is None else old.requested_revision + 1
        msg.applied_revision = msg.requested_revision
        msg.applied = True
        msg.transform_valid = True
        self.gates[key] = msg
        self.events.append(("gate", request.tunnel_id, request.open))

    def posture(self, request):
        self.command_count.append(request.command)
        self.events.append(("posture", request.command))
        self.state.tid = request.tid
        self.state.state = (
            PostureState.TUNNEL_READY
            if request.command == PostureCmd.TUNNEL
            else PostureState.NORMAL_READY
        )
        if self.case == "mechanism_fault" and request.command == PostureCmd.TUNNEL:
            self.state.state = PostureState.FAULT
            self.state.error_code = PostureState.FOLD_TIMEOUT

    def navigate(self, handle):
        index = len(self.navigation)
        self.navigation.append(handle.request)
        self.events.append(("nav", index))
        if self.case == "cycle" and index == 1:
            # The match must finish the mechanism sequence before choosing supply.
            self.hp.blue_7_hp = 100
        deadline = time.monotonic() + (
            8.0
            if self.case in ("cancel_tunnel", "match_end_tunnel") and index == 1
            else 0.2
        )
        while time.monotonic() < deadline:
            if handle.is_cancel_requested:
                handle.canceled()
                return NavigateToPose.Result()
            handle.publish_feedback(NavigateToPose.Feedback())
            time.sleep(0.02)
        if (self.case in ("cross_abort", "retreat_abort") and index == 1) or (
            self.case == "retreat_abort" and index == 2
        ):
            handle.abort()
        else:
            handle.succeed()
        return NavigateToPose.Result()

    def wait(self, condition, timeout=10):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            assert self.process.poll() is None, self.log_path.read_text()
            if condition():
                return
            time.sleep(0.02)
        raise AssertionError((self.events, self.log_path.read_text()))

    def start(self, tree_name="rmul_2027"):
        assert self.client.wait_for_server(timeout_sec=10), self.log_path.read_text()
        goal = ExecuteTree.Goal()
        goal.target_tree = tree_name
        future = self.client.send_goal_async(goal)
        self.wait(future.done)
        self.handle = future.result()
        return self.handle

    def cancel(self):
        future = self.handle.cancel_goal_async()
        self.wait(future.done)
        result = self.handle.get_result_async()
        self.wait(result.done)
        return result.result()

    def close(self):
        if self.process.poll() is None:
            os.killpg(self.process.pid, signal.SIGINT)
            try:
                self.process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(self.process.pid, signal.SIGKILL)
                self.process.wait()
        self.log.close()
        self.nav_server.destroy()
        self.executor.shutdown(timeout_sec=3)
        self.thread.join(timeout=3)
        self.node.destroy_node()


@pytest.mark.parametrize(
    "case",
    [
        "cycle",
        "cross_abort",
        "retreat_abort",
        "mechanism_fault",
        "uncalibrated",
        "missing_data",
        "invalid_hp",
        "zero_hp",
        "red_hp",
        "cancel_tunnel",
        "match_end_tunnel",
    ],
)
def test_match_workflow(case):
    rclpy.init()
    peers = None
    with tempfile.TemporaryDirectory(prefix="pb_match_workflow_") as directory:
        try:
            peers = MatchPeers(case, directory, calibrated=case != "uncalibrated")
            if case == "missing_data":
                peers.send_hp = False
                peers.send_rfid = False
            if case in ("invalid_hp", "zero_hp"):
                peers.hp.hp_valid_mask = 0x0C00
                peers.hp.blue_7_hp = 0
            if case == "red_hp":
                peers.hp.hp_valid_mask = 0x0F0F
                peers.hp.blue_7_hp = 0
                peers.hp.red_7_hp = 400
            handle = peers.start()
            if case == "uncalibrated":
                assert not handle.accepted
                assert not peers.navigation and not peers.goals
                return
            assert handle.accepted, peers.log_path.read_text()
            peers.wait(lambda: bool(peers.stops))
            assert not peers.navigation and not peers.goals, "Moved before match start"
            peers.game.game_progress = GameStatus.RUNNING
            if case == "missing_data":
                time.sleep(0.35)
                assert not peers.navigation and not peers.goals
                peers.send_hp = True
                time.sleep(0.2)
                assert not peers.navigation and not peers.goals
                peers.send_rfid = True
            if case in ("invalid_hp", "zero_hp"):
                time.sleep(0.35)
                assert (
                    not peers.navigation and not peers.goals
                ), "Missing HP was treated as zero HP"
                if case == "zero_hp":
                    peers.hp.hp_valid_mask = 0x0FF0
                    peers.wait(lambda: bool(peers.goals))
                    assert peers.goals[-1].pose.position.x == pytest.approx(-4.0)
                    assert not peers.navigation, "Valid zero HP should return to supply"
                    assert peers.cancel().status == 5
                    return
                peers.hp.blue_7_hp = 400
                peers.hp.hp_valid_mask = 0x0FF0
            if case in ("cancel_tunnel", "match_end_tunnel"):
                peers.wait(lambda: len(peers.navigation) == 2)
                if case == "match_end_tunnel":
                    peers.game.game_progress = GameStatus.GAME_OVER
                    time.sleep(0.35)
                    assert peers.command_count == [PostureCmd.TUNNEL]
                    assert not peers.goals
                assert peers.cancel().status == 5
                assert peers.command_count == [PostureCmd.TUNNEL]
                peers.game.game_progress = GameStatus.RUNNING
                retry = peers.start()
                assert retry.accepted
                peers.wait(lambda: bool(peers.goals))
                assert peers.goals[-1].pose.position.x == pytest.approx(-1.2)
                time.sleep(0.2)
                assert len(peers.navigation) == 2
                assert peers.command_count == [PostureCmd.TUNNEL]
                assert not retry.get_result_async().done()
                assert peers.cancel().status == 5
                return
            if case in ("mechanism_fault", "retreat_abort"):
                result = handle.get_result_async()
                peers.wait(result.done)
                assert result.result().status == 6
                navigation_count = 1 if case == "mechanism_fault" else 3
                assert len(peers.navigation) == navigation_count and not peers.goals
                posture_count = len(peers.command_count)
                retry = peers.start()
                assert retry.accepted
                peers.wait(lambda: bool(peers.goals))
                assert peers.goals[-1].pose.position.x == pytest.approx(-1.2)
                time.sleep(0.2)
                assert len(peers.navigation) == navigation_count
                assert len(peers.command_count) == posture_count
                assert not retry.get_result_async().done()
                assert peers.cancel().status == 5
                return
            if case == "cycle":
                peers.wait(lambda: bool(peers.goals))
                assert peers.goals[-1].pose.position.x == pytest.approx(-4.0)
                assert peers.command_count == [PostureCmd.TUNNEL, PostureCmd.NORMAL]
                assert len(peers.navigation) == 2
                peers.rfid.status = 1
                time.sleep(0.15)
                count = len(peers.goals)
                peers.hp.blue_7_hp = 250
                time.sleep(0.3)
                assert (
                    len(peers.goals) == count
                ), "Left supply before recovery threshold"
                peers.hp.blue_7_hp = 400
                peers.wait(
                    lambda: peers.goals[-1].pose.position.x == pytest.approx(-1.2)
                )
                peers.hp.blue_7_hp = 100
                peers.rfid.status = 0
                peers.wait(
                    lambda: peers.goals[-1].pose.position.x == pytest.approx(-4.0)
                )
                peers.hp.blue_7_hp = 400
                peers.wait(
                    lambda: peers.goals[-1].pose.position.x == pytest.approx(-1.2)
                )
                assert len(peers.navigation) == 2
                assert peers.cancel().status == 5
                before = len(peers.navigation)
                retry = peers.start()
                assert retry.accepted
                time.sleep(0.4)
                assert (
                    len(peers.navigation) == before
                ), "Re-execution reset first departure"
                peers.game.game_progress = GameStatus.PREPARATION
                time.sleep(0.2)
                peers.game.game_progress = GameStatus.RUNNING
                peers.wait(lambda: len(peers.navigation) >= before + 2)
                peers.wait(lambda: len(peers.command_count) == 4)
                assert peers.cancel().status == 5
            else:
                peers.wait(
                    lambda: bool(peers.goals)
                    and peers.goals[-1].pose.position.x == pytest.approx(-1.2)
                    and bool(peers.limits)
                    and peers.limits[-1] == 0.0
                )
                assert len(peers.navigation) == (3 if case == "cross_abort" else 2)
                assert peers.command_count == [PostureCmd.TUNNEL, PostureCmd.NORMAL]
                assert peers.limits[-1] == 0.0
                assert all(not state.open for state in peers.gates.values())
                if case == "cross_abort":
                    assert peers.navigation[2].pose.pose.position.x == pytest.approx(
                        -3.25
                    )
                assert peers.cancel().status == 5
                if case == "cross_abort":
                    goals_before = len(peers.goals)
                    retry = peers.start()
                    assert retry.accepted
                    peers.wait(lambda: len(peers.goals) > goals_before)
                    assert len(peers.navigation) == 3
                    assert peers.command_count == [PostureCmd.TUNNEL, PostureCmd.NORMAL]
                    assert peers.cancel().status == 5
        finally:
            if peers is not None:
                peers.close()
            rclpy.shutdown()


def test_real_default_tree_uses_current_referee_fields():
    """The real bringup still selects rmul_2025; exercise its updated ports too."""
    rclpy.init()
    peers = None
    with tempfile.TemporaryDirectory(prefix="pb_real_referee_") as directory:
        try:
            peers = MatchPeers("real_default", directory)
            peers.hp.hp_valid_mask = 0x0C00
            peers.hp.blue_7_hp = 0
            handle = peers.start("rmul_2025")
            assert handle.accepted, peers.log_path.read_text()
            time.sleep(0.25)
            assert not peers.goals
            peers.game.game_progress = GameStatus.RUNNING
            time.sleep(0.25)
            assert not peers.goals, "Missing sentry HP triggered a navigation goal"
            peers.hp.blue_7_hp = 400
            peers.hp.hp_valid_mask = 0x0FF0
            peers.wait(lambda: bool(peers.goals))
            assert peers.goals[-1].pose.position.x == pytest.approx(4.65)
            peers.hp.blue_7_hp = 100
            peers.wait(lambda: peers.goals[-1].pose.position.x == pytest.approx(0.0))
            peers.rfid.status = 1
            peers.hp.blue_7_hp = 400
            peers.wait(lambda: peers.goals[-1].pose.position.x == pytest.approx(4.65))
            assert not peers.navigation and not peers.command_count
            assert peers.cancel().status == 5
        finally:
            if peers is not None:
                peers.close()
            rclpy.shutdown()
