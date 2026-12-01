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

"""Test actual GICP registration with map and legacy PCD coordinates."""
import math
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time

from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import TransformStamped
import numpy as np
import pytest
import rclpy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_msgs.msg import TFMessage
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster
import yaml


@pytest.mark.parametrize(
    "mode,with_mount", [("map", False), ("map", True), ("legacy", True)]
)
def test_prior_coordinates_in_real_registration(mode, with_mount):
    rclpy.init()
    node = rclpy.create_node("pcd_frame_peer")
    transforms = []

    def receive(message):
        transforms.extend(
            t
            for t in message.transforms
            if t.header.frame_id == "map" and t.child_frame_id == "odom"
        )

    subscription = node.create_subscription(TFMessage, "/tf", receive, 10)
    publisher = node.create_publisher(PointCloud2, "/pcd_frame/registered_scan", 10)
    broadcaster = StaticTransformBroadcaster(node)
    roll = math.radians(7)
    mounting = TransformStamped()
    mounting.header.stamp = node.get_clock().now().to_msg()
    mounting.header.frame_id = "base_footprint"
    mounting.child_frame_id = "front_mid360"
    mounting.transform.translation.x = 0.15
    mounting.transform.translation.y = -0.1
    mounting.transform.translation.z = 0.2
    mounting.transform.rotation.x = math.sin(roll / 2)
    mounting.transform.rotation.w = math.cos(roll / 2)
    if with_mount:
        broadcaster.sendTransform(mounting)
    xs, ys, zs = (
        np.linspace(-1, 2, 23),
        np.linspace(-1.3, 1, 23),
        np.linspace(0.1, 1.5, 23),
    )
    points = np.array(
        [(x, y, 0.1) for x in xs for y in ys]
        + [(-1.2, y, z) for y in ys for z in zs]
        + [(x, 1.4, z) for x in xs for z in zs],
        dtype=np.float32,
    )
    process = None
    with tempfile.TemporaryDirectory(prefix="prior_pcd_frame_") as directory:
        folder = Path(directory)
        pcd = folder / "map.pcd"
        with pcd.open("w") as file:
            file.write(
                "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\n"
                "COUNT 1 1 1\nWIDTH %d\nHEIGHT 1\nPOINTS %d\nDATA ascii\n"
                % (len(points), len(points))
            )
            np.savetxt(file, points)
        params = {
            "prior_pcd_file": str(pcd),
            "map_frame": "map",
            "odom_frame": "odom",
            "base_frame": "base_footprint",
            "robot_base_frame": "upper_platform",
            "lidar_frame": "front_mid360",
            "num_threads": 1,
            "num_neighbors": 12,
            "global_leaf_size": 0.04,
            "registered_leaf_size": 0.04,
            "max_dist_sq": 3.0,
            "init_pose": [0.07, -0.03, 0.02, 0.02, -0.01, 0.02],
        }
        if mode == "map":
            params["prior_pcd_frame"] = "map"
        (folder / "params.yaml").write_text(
            yaml.safe_dump(
                {"/pcd_frame/small_gicp_relocalization": {"ros__parameters": params}}
            )
        )
        log = (folder / "node.log").open("w")
        try:
            executable = Path(get_package_prefix("small_gicp_relocalization")) / (
                "lib/small_gicp_relocalization/small_gicp_relocalization_node"
            )
            process = subprocess.Popen(
                [
                    str(executable),
                    "--ros-args",
                    "-r",
                    "__ns:=/pcd_frame",
                    "--params-file",
                    str(folder / "params.yaml"),
                ],
                stdout=log,
                stderr=subprocess.STDOUT,
                start_new_session=True,
            )
            expected_translation = [0.15, -0.1, 0.2] if mode == "legacy" else [0, 0, 0]
            expected_quaternion = (
                [math.sin(roll / 2), 0, 0, math.cos(roll / 2)]
                if mode == "legacy"
                else [0, 0, 0, 1]
            )
            end = time.monotonic() + 12
            matched = False
            while time.monotonic() < end:
                assert process.poll() is None, (folder / "node.log").read_text()
                header = Header()
                header.frame_id = "odom"
                header.stamp = node.get_clock().now().to_msg()
                publisher.publish(point_cloud2.create_cloud_xyz32(header, points))
                rclpy.spin_once(node, timeout_sec=0.05)
                if not transforms:
                    continue
                transform = transforms[-1].transform
                t, q = transform.translation, transform.rotation
                actual_quaternion = np.array([q.x, q.y, q.z, q.w])
                if (
                    np.allclose([t.x, t.y, t.z], expected_translation, atol=0.002)
                    and abs(np.dot(actual_quaternion, expected_quaternion)) > 0.999999
                ):
                    matched = True
                    break
            assert matched, (mode, transforms[-1:], (folder / "node.log").read_text())
        finally:
            if process is not None and process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
                try:
                    process.wait(timeout=4)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait()
            log.close()
            node.destroy_node()
            rclpy.shutdown()
