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
import pytest
import rclpy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState
from rmoss_interfaces.msg import PostureCmd, PostureState
from pb_rm_interfaces.msg import (
    AutoAimCmd,
    AutoAimData,
    Buff,
    EventData,
    GameRobotHP,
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
    return bytearray(packet)


@pytest.mark.parametrize("invert_xy", [False, True])
def test_navigation_posture_and_referee_serial_mapping(invert_xy):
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
            "event",
            "hp",
            "buff",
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
    subscriptions.extend(
        [
            node.create_subscription(
                EventData, "referee/event_data", samples["event"].append, 10
            ),
            node.create_subscription(
                GameRobotHP, "referee/all_robot_hp", samples["hp"].append, 10
            ),
            node.create_subscription(Buff, "referee/buff", samples["buff"].append, 10),
        ]
    )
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
            f"invert_navigation_xy:={str(invert_xy).lower()}",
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
        expected = (-0.4, 0.2, 0.3) if invert_xy else (0.4, -0.2, 0.3)
        wait(lambda: abs(struct.unpack_from("<f", outgoing[-1], 8)[0] - expected[0]) < 1e-5)
        actual = struct.unpack_from("<fff", outgoing[-1], 8)
        assert actual == pytest.approx(expected)
        wait(lambda: struct.unpack_from("<fff", outgoing[-1], 8) == (0.0, 0.0, 0.0))
        assert posture_outgoing and posture_outgoing[-1][8:10] == bytes(
            [9, 1]
        ), "velocity expiry changed posture"

        # Timestamp includes raw SOF and 0x5B values; split across arbitrary reads.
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
            "<I4f5f", 0x5B5A, 1.0, 0.0, 0.0, 0.0, 0.2, 0.3, -0.1, -0.2, 22.0
        )
        packet = frame(2, payload)
        assert len(packet) == 46 and packet[1] == 40
        os.write(master, packet[:7])
        pump()
        os.write(master, packet[7:])
        wait(lambda: samples["aim"])
        feedback = samples["aim"][-1]
        assert list(feedback.q) == [1.0, 0.0, 0.0, 0.0]
        assert not hasattr(feedback, "mode") and not hasattr(feedback, "bullet_count")
        assert abs(feedback.bullet_speed - 22) < 1e-5
        assert abs(feedback.pitch_vel + 0.2) < 1e-5
        # The old 49-byte layout must not be mistaken for the shortened upload.
        count = len(samples["aim"])
        old_payload = struct.pack(
            "<IB4f5fH", 1, 1, 1.0, 0.0, 0.0, 0.0, 0.2, 0.3, -0.1, -0.2, 22.0, 17
        )
        os.write(master, frame(2, old_payload) + packet)
        wait(lambda: len(samples["aim"]) > count)
        end = time.monotonic() + 0.1
        while time.monotonic() < end:
            pump()
        assert len(samples["aim"]) == count + 1, "old upload layout was accepted"
        # Continuous world yaw must survive the bridge, even outside [-pi, pi].
        continuous = frame(
            2,
            struct.pack(
                "<I9f", 1234, 0.5, 0.5, -0.5, 0.5, 7.25, -0.6, 0.11, 0.12, 18.5
            ),
        )
        assert continuous[:3] == bytes([0x5A, 0x28, 0x02]) and len(continuous) == 46
        os.write(master, continuous)
        wait(lambda: abs(samples["aim"][-1].yaw - 7.25) < 1e-5)
        snapshot = samples["aim"][-1]
        assert list(snapshot.q) == [0.5, 0.5, -0.5, 0.5]
        assert abs(snapshot.yaw_vel + 0.6) < 1e-5
        assert (
            abs(snapshot.pitch - 0.11) < 1e-5 and abs(snapshot.pitch_vel - 0.12) < 1e-5
        )
        assert snapshot.bullet_speed == 18.5
        generic = struct.pack("<I", 1) + struct.pack("<10sBf", b"probe", 0, 0.75)
        generic += bytes(9 * 15)
        os.write(master, frame(1, generic))
        wait(lambda: samples["debug"])
        assert abs(samples["debug"][-1].data - 0.75) < 1e-5
        os.write(master, frame(5, struct.pack("<Ifff", 1, 0.1, 0.2, 0.3)))
        wait(lambda: samples["pid"])
        assert abs(samples["pid"][-1].data - 0.3) < 1e-5

        # Golden frame from the firmware document: 0x5A/0x5B in the timestamp are raw.
        golden = bytes.fromhex("5A 07 07 2E 5A 5B 00 00 04 2C 01 AE FE")
        os.write(master, golden[:5])
        pump()
        assert not samples["game"], "half frame was published"
        os.write(master, golden[5:])
        wait(lambda: samples["game"])
        game = samples["game"][-1]
        assert (game.timestamp_ms, game.game_progress, game.stage_remain_time_s) == (
            0x5B5A,
            4,
            300,
        )

        event = frame(4, struct.pack("<III", 0x5B5A, 0x5B5A0001, 0x0FFF0000))
        hp_values = (500, 300, 200, 0, 0, 0, 0, 0, 5000, 4000, 1500, 1600)
        hp = frame(6, struct.pack("<IH12H", 0x5B5A, 0x0F0F, *hp_values))
        rfid = frame(
            10,
            struct.pack(
                "<IIH", 0x5B5A, (1 << 0) | (1 << 11) | (1 << 12) | (1 << 13), 0x5B5A
            ),
        )
        buff = frame(15, struct.pack("<IBHBBH", 0x5B5A, 10, 1000, 20, 30, 400))
        assert [len(packet) for packet in (event, hp, golden, rfid, buff)] == [
            18,
            36,
            13,
            16,
            17,
        ]
        # Multiple frames in one write, split in the next frame's header.
        combined = event + hp + rfid + buff
        os.write(master, combined[: len(event) + 2])
        pump()
        os.write(master, combined[len(event) + 2 :])
        wait(lambda: all(samples[key] for key in ("event", "hp", "rfid", "buff")))
        assert (samples["event"][-1].event_data, samples["event"][-1].event_data_2) == (
            0x5B5A0001,
            0x0FFF0000,
        )
        actual_hp = samples["hp"][-1]
        fields = (
            "red_1_hp",
            "red_3_hp",
            "red_4_hp",
            "red_7_hp",
            "blue_1_hp",
            "blue_3_hp",
            "blue_4_hp",
            "blue_7_hp",
            "red_base_hp",
            "blue_base_hp",
            "outpost_r_hp",
            "outpost_b_hp",
        )
        assert actual_hp.hp_valid_mask == 0x0F0F
        assert tuple(getattr(actual_hp, field) for field in fields) == hp_values
        assert not hasattr(actual_hp, "red_2_robot_hp")
        assert (samples["rfid"][-1].status, samples["rfid"][-1].status_2) == (
            0x3801,
            0x5B5A,
        )
        actual_buff = samples["buff"][-1]
        assert (
            actual_buff.recovery_percent,
            actual_buff.cooling_value,
            actual_buff.defence_percent,
            actual_buff.vulnerability_percent,
            actual_buff.attack_percent,
        ) == (10, 1000, 20, 30, 400)
        assert not hasattr(actual_buff, "remaining_energy")
        assert all(
            samples[key][-1].timestamp_ms == 0x5B5A
            for key in ("event", "hp", "rfid", "buff")
        )

        # The bridge must preserve missing-vs-zero semantics, not invent HP validity.
        for mask in (0x0FF0, 0x0C00):
            os.write(master, frame(6, struct.pack("<IH12H", 77, mask, *([0] * 12))))
            wait(lambda: samples["hp"][-1].hp_valid_mask == mask)
            assert samples["hp"][-1].blue_7_hp == samples["hp"][-1].red_7_hp == 0

        # Reject bad headers/CRC/lengths and the old buff ID, then recover the next frame.
        bad_header = bytearray(golden)
        bad_header[3] ^= 1
        bad_crc = bytearray(golden)
        bad_crc[-1] ^= 1
        before = {key: len(samples[key]) for key in ("game", "event", "buff")}
        os.write(
            master,
            b"\x00\x5B\x02"
            + bad_header
            + bad_crc
            + frame(4, struct.pack("<IH", 1, 0))
            + frame(13, struct.pack("<IBHBBH", 1, 10, 1000, 20, 30, 400))
            + golden,
        )
        wait(lambda: len(samples["game"]) > before["game"])
        end = time.monotonic() + 0.1
        while time.monotonic() < end:
            pump()
        assert len(samples["game"]) == before["game"] + 1
        assert len(samples["event"]) == before["event"]
        assert len(samples["buff"]) == before["buff"]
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
