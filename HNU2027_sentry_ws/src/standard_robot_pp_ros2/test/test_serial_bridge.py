# Copyright 2025 SMBU-PolarBear-Robotics-Team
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

"""Exercise the installed serial bridge with a PTY, never a hardware port."""
import os
from pathlib import Path
import pty
import select
import struct
import subprocess
import tempfile
import time
import tty

from ament_index_python.packages import get_package_prefix
import rclpy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState
from rmoss_interfaces.msg import PostureCmd, PostureState
from pb_rm_interfaces.msg import (
    AutoAimCmd,
    AutoAimData,
    GameStatus,
    RobotStatus,
    RfidStatus,
    RobotStateInfo,
)
from example_interfaces.msg import Float64
from rclpy.qos import QoSProfile, DurabilityPolicy


def crc(data, polynomial, initial):
    value = initial
    for byte in data:
        value ^= byte
        for _ in range(8):
            value = (value >> 1) ^ polynomial if value & 1 else value >> 1
    return value


def frame(identifier, payload):
    header = bytes([0x5A, len(payload), identifier])
    packet = header + bytes([crc(header, 0x8C, 0xFF)]) + payload
    packet += struct.pack("<H", crc(packet, 0x8408, 0xFFFF))
    escaped = bytearray(packet[:1])
    for byte in packet[1:]:
        escaped.extend(
            [0x5B, 1 if byte == 0x5A else 2] if byte in (0x5A, 0x5B) else [byte]
        )
    return escaped


def test_navigation_posture_and_referee_serial_mapping():
    rclpy.init()
    node = rclpy.create_node("serial_contract_driver", namespace="serial_contract")
    samples = {
        name: []
        for name in (
            "posture",
            "joint",
            "gimbal_joint",
            "motion",
            "aim",
            "info",
            "pid",
            "debug",
            "game",
            "robot",
            "rfid",
        )
    }
    qos = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    subscriptions = [
        node.create_subscription(
            AutoAimData, "serial/auto_aim", samples["aim"].append, 10
        ),
        node.create_subscription(
            Twist, "serial/robot_motion", samples["motion"].append, 10
        ),
        node.create_subscription(
            RobotStateInfo, "serial/robot_state_info", samples["info"].append, 10
        ),
        node.create_subscription(
            JointState, "serial/gimbal_joint_state", samples["gimbal_joint"].append, 10
        ),
        node.create_subscription(
            Float64, "serial/debug/pid_out", samples["pid"].append, 10
        ),
        node.create_subscription(
            Float64, "serial/debug/probe", samples["debug"].append, 10
        ),
        node.create_subscription(
            PostureState, "robot_base/posture_state", samples["posture"].append, qos
        ),
        node.create_subscription(
            JointState, "serial/chassis_joint_state", samples["joint"].append, 10
        ),
        node.create_subscription(
            GameStatus, "referee/game_status", samples["game"].append, 10
        ),
        node.create_subscription(
            RobotStatus, "referee/robot_status", samples["robot"].append, 10
        ),
        node.create_subscription(
            RfidStatus, "referee/rfid_status", samples["rfid"].append, 10
        ),
    ]
    velocity = node.create_publisher(Twist, "cmd_vel", 10)
    aim = node.create_publisher(AutoAimCmd, "cmd_auto_aim", 10)
    posture = node.create_publisher(PostureCmd, "robot_base/posture_cmd", 10)
    master, slave = pty.openpty()
    tty.setraw(slave)
    os.set_blocking(master, False)
    executable = (
        Path(get_package_prefix("standard_robot_pp_ros2"))
        / "lib/standard_robot_pp_ros2/standard_robot_pp_ros2_node"
    )
    buffer = bytearray()
    outgoing = []
    aim_outgoing = []
    posture_outgoing = []
    log = tempfile.TemporaryFile(mode="w+")
    process = subprocess.Popen(
        [
            str(executable),
            "--ros-args",
            "-r",
            "__ns:=/serial_contract",
            "-p",
            "device_name:=" + os.ttyname(slave),
            "-p",
            "baud_rate:=115200",
            "-p",
            "flow_control:=none",
            "-p",
            "parity:=none",
            "-p",
            'stop_bits:="1"',
            "-p",
            "cmd_vel_timeout:=0.15",
            "-p",
            "record_rosbag:=false",
            "-p",
            "set_detector_color:=false",
            "-p",
            "debug:=true",
        ],
        stdout=log,
        stderr=subprocess.STDOUT,
    )

    def pump():
        rclpy.spin_once(node, timeout_sec=0.01)
        if select.select([master], [], [], 0)[0]:
            buffer.extend(os.read(master, 65536))
        while buffer:
            if buffer[0] != 0x5A:
                del buffer[0]
                continue
            if len(buffer) < 4:
                break
            size = buffer[1] + 6
            if len(buffer) < size:
                break
            packet = bytes(buffer[:size])
            del buffer[:size]
            assert crc(packet[:3], 0x8C, 0xFF) == packet[3]
            assert (
                crc(packet[:-2], 0x8408, 0xFFFF) == struct.unpack("<H", packet[-2:])[0]
            )
            expected = {1: 22, 2: 35, 3: 12}
            assert len(packet) == expected[packet[2]]
            assert packet[1] == len(packet) - 6
            {1: outgoing, 2: aim_outgoing, 3: posture_outgoing}[packet[2]].append(
                packet
            )
        assert process.poll() is None, "serial bridge exited"

    def wait(predicate, timeout=6):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            pump()
            if predicate():
                return
        log.seek(0)
        raise AssertionError(log.read())

    try:
        wait(
            lambda: outgoing
            and velocity.get_subscription_count()
            and posture.get_subscription_count()
            and aim.get_subscription_count()
        )
        assert not posture_outgoing, "startup must not request unfold"
        assert not aim_outgoing, "startup must not fabricate an aim request"
        request = PostureCmd(tid=9, command=PostureCmd.TUNNEL)
        posture.publish(request)
        wait(lambda: posture_outgoing and posture_outgoing[-1][8:10] == bytes([9, 1]))
        command = Twist()
        command.linear.x, command.linear.y, command.angular.z = 0.4, -0.2, 0.3
        velocity.publish(command)
        wait(lambda: abs(struct.unpack_from("<f", outgoing[-1], 8)[0] - 0.4) < 1e-5)
        actual = struct.unpack_from("<fff", outgoing[-1], 8)
        assert all(abs(a - b) < 1e-5 for a, b in zip(actual, (0.4, -0.2, 0.3)))
        wait(lambda: struct.unpack_from("<fff", outgoing[-1], 8) == (0.0, 0.0, 0.0))
        assert posture_outgoing and posture_outgoing[-1][8:10] == bytes(
            [9, 1]
        ), "velocity expiry changed posture"

        # Timestamp includes both escaped byte values; split across arbitrary reads.
        info = frame(14, struct.pack("<IBBB", 0x5B5A, 9, 3, 0))
        os.write(master, info[:5])
        pump()
        os.write(master, info[5:])
        wait(lambda: samples["posture"])
        status = samples["posture"][-1]
        assert (status.tid, status.state, status.error_code) == (9, 3, 0)
        assert (
            abs(
                node.get_clock().now().nanoseconds / 1e9
                - status.stamp.sec
                - status.stamp.nanosec / 1e9
            )
            < 0.5
        )
        assert not hasattr(status, "feedback_ready") and not hasattr(status, "command")
        count = len(samples["posture"])
        os.write(master, frame(3, struct.pack("<IHBBBB", 1, 0, 0x1F, 9, 3, 0)))
        end = time.monotonic() + 0.1
        while time.monotonic() < end:
            pump()
        assert (
            len(samples["posture"]) == count
        ), "old mixed RobotInfo posture was accepted"
        os.write(master, frame(14, struct.pack("<IBBB", 2, 9, 6, 1)))
        wait(lambda: samples["posture"][-1].state == PostureState.FAULT)
        assert samples["posture"][-1].error_code == PostureState.FEEDBACK_TIMEOUT

        os.write(master, frame(8, struct.pack("<Ifff", 1, 0.1, 0.2, 0.3)))
        wait(lambda: samples["motion"])
        assert abs(samples["motion"][-1].linear.x - 0.1) < 1e-5
        assert not samples["joint"], "motion packet must not publish big_yaw"
        os.write(master, frame(12, struct.pack("<Ifff", 1, 0.11, -0.22, 0.7)))
        wait(lambda: samples["joint"] and samples["gimbal_joint"])
        assert samples["joint"][-1].name == ["big_yaw"]
        assert abs(samples["joint"][-1].position[0] - 0.7) < 1e-5
        assert samples["gimbal_joint"][-1].name == [
            "gimbal_pitch_odom_joint",
            "gimbal_yaw_odom_joint",
        ]

        os.write(master, frame(3, struct.pack("<IHB", 1, 0, 0x1F)))
        wait(lambda: samples["info"])
        assert samples["info"][-1].chassis_state == 1
        assert samples["info"][-1].custom_controller_state == 1

        # The complete SP payload is forwarded without posture/mode arbitration.
        values = (0.2, 0.3, 0.4, -0.1, -0.2, -0.3)
        request = AutoAimCmd(
            mode=2,
            yaw=values[0],
            yaw_vel=values[1],
            yaw_acc=values[2],
            pitch=values[3],
            pitch_vel=values[4],
            pitch_acc=values[5],
        )
        aim.publish(request)
        wait(lambda: aim_outgoing)
        assert aim_outgoing[-1][8] == 2
        assert all(
            abs(a - b) < 1e-5
            for a, b in zip(struct.unpack_from("<6f", aim_outgoing[-1], 9), values)
        )
        count = len(aim_outgoing)
        request.mode = 0
        aim.publish(request)
        wait(lambda: len(aim_outgoing) > count and aim_outgoing[-1][8] == 0)

        payload = struct.pack(
            "<IB4f5fH", 0x5B5A, 1, 1.0, 0.0, 0.0, 0.0, 0.2, 0.3, -0.1, -0.2, 22.0, 17
        )
        packet = frame(2, payload)
        os.write(master, packet[:7])
        pump()
        os.write(master, packet[7:])
        wait(lambda: samples["aim"])
        feedback = samples["aim"][-1]
        assert list(feedback.q) == [1.0, 0.0, 0.0, 0.0]
        assert feedback.mode == 1 and feedback.bullet_count == 17
        assert abs(feedback.bullet_speed - 22) < 1e-5
        assert abs(feedback.pitch_vel + 0.2) < 1e-5
        generic = struct.pack("<I", 1) + struct.pack("<10sBf", b"probe", 0, 0.75)
        generic += bytes(9 * 15)
        os.write(master, frame(1, generic))
        wait(lambda: samples["debug"])
        assert abs(samples["debug"][-1].data - 0.75) < 1e-5
        os.write(master, frame(5, struct.pack("<Ifff", 1, 0.1, 0.2, 0.3)))
        wait(lambda: samples["pid"])
        assert abs(samples["pid"][-1].data - 0.3) < 1e-5

        os.write(master, frame(7, struct.pack("<IBH", 1, 4, 300)))
        os.write(
            master,
            frame(
                11,
                struct.pack(
                    "<IBBHHHHHfffBHH",
                    1,
                    7,
                    1,
                    180,
                    400,
                    40,
                    400,
                    360,
                    0.0,
                    0.0,
                    0.0,
                    0,
                    12,
                    3,
                ),
            ),
        )
        os.write(master, frame(10, struct.pack("<II", 1, 1 << 19)))
        wait(lambda: samples["game"] and samples["robot"] and samples["rfid"])
        assert (
            samples["game"][-1].game_progress,
            samples["game"][-1].stage_remain_time,
        ) == (4, 300)
        robot = samples["robot"][-1]
        assert (
            robot.current_hp,
            robot.shooter_17mm_1_barrel_heat,
            robot.projectile_allowance_17mm,
        ) == (180, 360, 12)
        assert samples["rfid"][-1].friendly_supply_zone_non_exchange
    finally:
        process.terminate()
        try:
            process.wait(timeout=2)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()
        os.close(master)
        os.close(slave)
        node.destroy_node()
        rclpy.shutdown()
        log.close()
