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

"""A stopped command must also replace the synchronized velocity cache."""
import os
from pathlib import Path
import signal
import subprocess
import time

from ament_index_python.packages import get_package_prefix
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry, Path as NavPath


def test_stop_replaces_synchronized_velocity_cache():
    rclpy.init()
    node = rclpy.create_node("stop_cache_driver")
    samples = []
    sub = node.create_subscription(
        Twist,
        "/stop_cache/output",
        lambda message: samples.append(message.linear.x),
        10,
    )
    velocity = node.create_publisher(Twist, "/stop_cache/input", 10)
    odometry = node.create_publisher(Odometry, "/stop_cache/odom", 10)
    plan = node.create_publisher(NavPath, "/stop_cache/plan", 10)
    executable = Path(get_package_prefix("fake_vel_transform")) / (
        "lib/fake_vel_transform/fake_vel_transform_node"
    )
    process = subprocess.Popen(
        [
            str(executable),
            "--ros-args",
            "-r",
            "__node:=stop_cache_fake",
            "-p",
            "odom_topic:=/stop_cache/odom",
            "-p",
            "local_plan_topic:=/stop_cache/plan",
            "-p",
            "input_cmd_vel_topic:=/stop_cache/input",
            "-p",
            "output_cmd_vel_topic:=/stop_cache/output",
            "-p",
            "init_spin_speed:=0.0",
            "-p",
            "robot_base_frame:=upper_platform",
            "-p",
            "fake_robot_base_frame:=upper_platform_fake",
        ],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
        start_new_session=True,
    )
    try:

        def pump(command=None):
            stamp = node.get_clock().now().to_msg()
            odom = Odometry()
            odom.header.stamp = stamp
            odom.pose.pose.orientation.w = 1.0
            path = NavPath()
            path.header.stamp = stamp
            odometry.publish(odom)
            plan.publish(path)
            if command is not None:
                message = Twist()
                message.linear.x = command
                velocity.publish(message)
            rclpy.spin_once(node, timeout_sec=0.025)

        end = time.monotonic() + 5
        while time.monotonic() < end and not any(abs(x - 0.4) < 1e-5 for x in samples):
            pump(0.4)
        assert any(abs(x - 0.4) < 1e-5 for x in samples)
        samples.clear()
        end = time.monotonic() + 2
        while time.monotonic() < end and not any(abs(x) < 1e-6 for x in samples):
            pump(0.0)
        assert any(abs(x) < 1e-6 for x in samples)
        # Drain delivery, then publish only odometry/path: no new velocity refreshes.
        for _ in range(5):
            pump()
        samples.clear()
        for _ in range(20):
            pump()
        assert samples and all(abs(x) < 1e-6 for x in samples), samples
        # A nonzero command must expire even when synchronized inputs keep arriving.
        samples.clear()
        end = time.monotonic() + 2
        while time.monotonic() < end and not any(abs(x - 0.4) < 1e-5 for x in samples):
            pump(0.4)
        assert any(abs(x - 0.4) < 1e-5 for x in samples)
        end = time.monotonic() + 0.5
        while time.monotonic() < end:
            pump()
        samples.clear()
        for _ in range(8):
            pump()
        assert samples and all(abs(x) < 1e-6 for x in samples), samples
        # The wall timer also clears velocity when no synchronized inputs arrive.
        end = time.monotonic() + 2
        while time.monotonic() < end and not any(abs(x - 0.4) < 1e-5 for x in samples):
            pump(0.4)
        assert any(abs(x - 0.4) < 1e-5 for x in samples)
        end = time.monotonic() + 0.5
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.025)
        samples.clear()
        for _ in range(8):
            rclpy.spin_once(node, timeout_sec=0.025)
        assert samples and all(abs(x) < 1e-6 for x in samples), samples
    finally:
        if process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()
        node.destroy_node()
        rclpy.shutdown()
