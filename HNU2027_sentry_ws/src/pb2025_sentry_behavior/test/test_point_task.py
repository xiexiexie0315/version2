"""Run with ROS_DOMAIN_ID set to an unused domain and the workspace sourced."""
import os
from pathlib import Path
import signal
import subprocess
import time

import rclpy
from action_msgs.msg import GoalStatus
from btcpp_ros2_interfaces.action import ExecuteTree
from hnu_sentry_interfaces.action import TraverseTunnel
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient, ActionServer, CancelResponse
from rclpy.executors import MultiThreadedExecutor
from std_msgs.msg import Bool


def main():
    rclpy.init()
    node = rclpy.create_node("point_task_test")
    events = []
    outcome = "success"
    ready = True

    def tunnel(handle):
        events.append(("tunnel", handle.request.direction))
        result = TraverseTunnel.Result()
        if outcome == "cancel":
            deadline = time.monotonic() + 5
            while not handle.is_cancel_requested and time.monotonic() < deadline:
                time.sleep(0.02)
            if handle.is_cancel_requested:
                events.append(("cancel", None))
                handle.canceled()
            else:
                handle.abort()
            return result
        result.success = outcome == "success"
        result.safe_to_resume_navigation = outcome != "unsafe"
        result.terminal_phase = "complete" if result.success else "recovered"
        result.reason = outcome
        if result.success:
            handle.succeed()
        else:
            handle.abort()
        return result

    def nav(handle):
        events.append(("nav", handle.request.pose.pose.position.x))
        handle.succeed()
        return NavigateToPose.Result()

    tunnel_server = ActionServer(
        node, TraverseTunnel, "traverse_tunnel", tunnel,
        cancel_callback=lambda _: CancelResponse.ACCEPT)
    nav_server = ActionServer(node, NavigateToPose, "navigate_to_pose", nav)
    pub = node.create_publisher(Bool, "/tunnel/navigation_ready", 1)
    timer = node.create_timer(0.05, lambda: pub.publish(Bool(data=ready)))
    client = ActionClient(node, ExecuteTree, "pb2025_sentry_behavior")
    params = Path(__file__).resolve().parents[1] / "params/point_task.yaml"
    child = subprocess.Popen(
        ["ros2", "run", "pb2025_sentry_behavior", "pb2025_sentry_behavior_server",
         "--ros-args", "-r", "__node:=pb2025_sentry_behavior_server", "--params-file", str(params), "-p", "groot2_port:=17817"],
        start_new_session=True)
    executor = MultiThreadedExecutor()
    executor.add_node(node)

    def wait(predicate, timeout=8):
        deadline = time.monotonic() + timeout
        while not predicate() and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.04)
        assert predicate()

    def settle(seconds=0.25):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            executor.spin_once(timeout_sec=0.05)

    def send(payload):
        goal = ExecuteTree.Goal(target_tree="rmul_2027", payload=payload)
        future = client.send_goal_async(goal)
        wait(future.done)
        return future.result()

    def status(handle):
        future = handle.get_result_async()
        wait(future.done)
        return future.result().status

    try:
        wait(client.server_is_ready)
        settle(1)
        cases = [
            ("occupy bypass", "success", [("nav", -1.2)], True),
            ("retreat bypass", "success", [("nav", -4.0)], True),
            ("occupy tunnel", "success", [("tunnel", 0), ("nav", -1.2)], True),
            ("retreat tunnel", "success", [("tunnel", 1), ("nav", -4.0)], True),
            ("retreat tunnel fallback_bypass", "recovered", [("tunnel", 1), ("nav", -4.0)], True),
            ("occupy tunnel", "recovered", [("tunnel", 0)], False),
            ("occupy tunnel fallback_bypass", "unsafe", [("tunnel", 0)], False),
        ]
        for payload, outcome, expected, success in cases:
            events.clear()
            handle = send(payload)
            assert handle.accepted, payload
            assert (status(handle) == GoalStatus.STATUS_SUCCEEDED) == success, payload
            assert events == expected, (payload, events)
            print("PASS", payload, outcome, flush=True)
            settle()

        events.clear()
        outcome = "cancel"
        handle = send("occupy tunnel")
        assert handle.accepted
        wait(lambda: events == [("tunnel", 0)])
        assert not send("retreat bypass").accepted
        ready = False
        settle()
        cancellation = handle.cancel_goal_async()
        wait(cancellation.done)
        assert status(handle) == GoalStatus.STATUS_CANCELED
        assert events == [("tunnel", 0), ("cancel", None)]
        assert not send("retreat bypass").accepted
        ready = True
        settle()
        next_task = send("retreat bypass")
        assert next_task.accepted
        assert status(next_task) == GoalStatus.STATUS_SUCCEEDED
        assert events[-1] == ("nav", -4.0)
        print("PASS cancellation and readiness gate", flush=True)
    finally:
        os.killpg(child.pid, signal.SIGINT)
        child.wait(timeout=5)
        timer.cancel()
        tunnel_server.destroy()
        nav_server.destroy()
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
