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

"""Check the actual LoamInterface node with tilted mounting and LIO poses."""
import math
import os
from pathlib import Path
import signal
import subprocess
import time

from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
import numpy as np
import pytest
import rclpy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster


def rotation(roll, yaw=0.0):
    cr, sr, cy, sy = math.cos(roll), math.sin(roll), math.cos(yaw), math.sin(yaw)
    return np.array([[cy, -sy * cr, sy * sr], [sy, cy * cr, -cy * sr], [0, sr, cr]])


def quaternion(roll, yaw):
    return (
        math.sin(roll / 2) * math.cos(yaw / 2),
        math.sin(roll / 2) * math.sin(yaw / 2),
        math.cos(roll / 2) * math.sin(yaw / 2),
        math.cos(roll / 2) * math.cos(yaw / 2),
    )


def matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


class Peer:
    def __init__(self):
        rclpy.init()
        self.node = rclpy.create_node("alignment_peer")
        self.clouds = []
        self.odometry = []
        self.cloud_sub = self.node.create_subscription(
            PointCloud2, "/alignment/registered_scan", self.clouds.append, 10
        )
        self.odom_sub = self.node.create_subscription(
            Odometry, "/alignment/lidar_odometry", self.odometry.append, 10
        )
        self.cloud_pub = self.node.create_publisher(
            PointCloud2, "/alignment/cloud_registered", 10
        )
        self.odom_pub = self.node.create_publisher(
            Odometry, "/alignment/aft_mapped_to_init", 10
        )
        self.broadcaster = StaticTransformBroadcaster(self.node)
        executable = Path(get_package_prefix("loam_interface")) / (
            "lib/loam_interface/loam_interface_node"
        )
        self.process = subprocess.Popen(
            [
                str(executable),
                "--ros-args",
                "-r",
                "__ns:=/alignment",
                "-p",
                "state_estimation_topic:=aft_mapped_to_init",
                "-p",
                "registered_scan_topic:=cloud_registered",
                "-p",
                "base_frame:=base_footprint",
                "-p",
                "lidar_frame:=front_mid360",
                "-p",
                "odom_frame:=odom",
            ],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            start_new_session=True,
        )
        self.wait(
            lambda: self.cloud_pub.get_subscription_count() > 0
            and self.odom_pub.get_subscription_count() > 0
        )

    def wait(self, predicate, action=lambda: None, timeout=5):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            action()
            rclpy.spin_once(self.node, timeout_sec=0.02)
            assert self.process.poll() is None
            if predicate():
                return
        raise AssertionError("Expected aligned output was not received")

    def spin(self, seconds):
        end = time.monotonic() + seconds
        self.wait(lambda: time.monotonic() >= end)

    def mount(
        self, roll, yaw=0.006707180268, translation=(0.015861, -0.128339, 0.194838)
    ):
        transform = TransformStamped()
        transform.header.stamp = self.node.get_clock().now().to_msg()
        transform.header.frame_id = "base_footprint"
        transform.child_frame_id = "front_mid360"
        (
            transform.transform.translation.x,
            transform.transform.translation.y,
            (transform.transform.translation.z),
        ) = translation
        q = transform.transform.rotation
        q.x, q.y, q.z, q.w = quaternion(roll, yaw)
        self.broadcaster.sendTransform(transform)
        self.spin(0.15)
        return rotation(roll, yaw), np.array(translation)

    def pose(self, roll, yaw=0.0, position=(0.0, 0.0, 0.0), frame="camera_init"):
        message = Odometry()
        message.header.stamp = self.node.get_clock().now().to_msg()
        message.header.frame_id = frame
        message.child_frame_id = "body"
        q = message.pose.pose.orientation
        q.x, q.y, q.z, q.w = quaternion(roll, yaw)
        p = message.pose.pose.position
        p.x, p.y, p.z = position
        return message

    def send_pose(self, message):
        count = len(self.odometry)
        self.wait(
            lambda: len(self.odometry) > count, lambda: self.odom_pub.publish(message)
        )
        return self.odometry[-1]

    def cloud(self, points, frame="camera_init"):
        header = Header()
        header.frame_id = frame
        header.stamp = self.node.get_clock().now().to_msg()
        return point_cloud2.create_cloud_xyz32(
            header, np.asarray(points, dtype=np.float32)
        )

    def send_cloud(self, message):
        count = len(self.clouds)
        self.wait(
            lambda: len(self.clouds) > count, lambda: self.cloud_pub.publish(message)
        )
        return np.array(
            [
                [point[0], point[1], point[2]]
                for point in point_cloud2.read_points(
                    self.clouds[-1], field_names=("x", "y", "z"), skip_nans=False
                )
            ],
            dtype=float,
        )

    def close(self):
        if self.process.poll() is None:
            os.killpg(self.process.pid, signal.SIGINT)
            try:
                self.process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                os.killpg(self.process.pid, signal.SIGKILL)
                self.process.wait()
        self.node.destroy_node()
        rclpy.shutdown()


@pytest.fixture
def peer():
    instance = Peer()
    try:
        yield instance
    finally:
        instance.close()


@pytest.mark.parametrize("degrees", [0.0, 7.0, 30.0])
def test_gravity_aligned_ground_and_sensor_pose(peer, degrees):
    roll = math.radians(degrees)
    mounting, translation = peer.mount(roll)
    odometry = peer.send_pose(peer.pose(roll))
    ground = np.array(
        [[x, y, -translation[2]] for x in (-2.0, 0.0, 2.0) for y in (-2.0, 0.0, 2.0)]
    )
    result = peer.send_cloud(peer.cloud(ground))
    normal = np.linalg.svd(result - result.mean(axis=0))[2][-1]
    tilt = math.degrees(math.acos(np.clip(abs(normal[2]), 0, 1)))
    assert tilt < 0.01, "Gravity-aligned ground tilted by %.6f degrees" % tilt
    assert np.ptp(result[:, 2]) < 1e-5
    assert np.allclose(matrix(odometry.pose.pose.orientation), mounting, atol=1e-6)
    position = odometry.pose.pose.position
    assert np.allclose([position.x, position.y, position.z], translation, atol=1e-6)

    # Sensor pose retains mounting roll; inferred initial base pose is identity.
    assert np.allclose(
        matrix(odometry.pose.pose.orientation) @ mounting.T, np.eye(3), atol=1e-6
    )


def test_nonzero_initial_pose_and_later_motion_share_one_alignment(peer):
    roll = math.radians(7)
    mount, offset = peer.mount(roll)
    initial_rotation = rotation(roll, 0.4)
    initial_position = np.array([1.2, -0.7, 0.3])
    peer.send_pose(peer.pose(roll, 0.4, tuple(initial_position)))
    alignment = mount @ initial_rotation.T
    shift = offset - alignment @ initial_position
    moved_rotation = rotation(roll, 0.9)
    moved_position = np.array([1.8, -0.5, 0.35])
    output = peer.send_pose(peer.pose(roll, 0.9, tuple(moved_position)))
    p = output.pose.pose.position
    assert np.allclose([p.x, p.y, p.z], alignment @ moved_position + shift, atol=1e-6)
    assert np.allclose(
        matrix(output.pose.pose.orientation), alignment @ moved_rotation, atol=1e-6
    )
    points = np.array([[0.0, 0.0, 0.0], [1.0, 2.0, 0.0], [-2.0, 1.0, 0.0]])
    cloud = peer.send_cloud(peer.cloud(points))
    assert np.allclose(cloud, (alignment @ points.T).T + shift, atol=1e-5)


def test_uninitialized_invalid_and_wrong_frame_inputs_are_not_published(peer):
    message = peer.cloud([[0.0, 0.0, 0.0]])
    for _ in range(5):
        peer.cloud_pub.publish(message)
        peer.spin(0.04)
    assert not peer.clouds
    peer.mount(math.radians(7))
    invalid = peer.pose(math.radians(7))
    invalid.pose.pose.orientation.w = 0.0
    invalid.pose.pose.orientation.x = 0.0
    for _ in range(5):
        peer.odom_pub.publish(invalid)
        peer.spin(0.04)
    assert not peer.odometry
    peer.send_pose(peer.pose(math.radians(7)))
    count = len(peer.odometry)
    for _ in range(5):
        peer.odom_pub.publish(peer.pose(0.0, frame="another_world"))
        peer.cloud_pub.publish(peer.cloud([[0.0, 0.0, 0.0]], frame="another_world"))
        peer.spin(0.04)
    assert len(peer.odometry) == count and not peer.clouds
