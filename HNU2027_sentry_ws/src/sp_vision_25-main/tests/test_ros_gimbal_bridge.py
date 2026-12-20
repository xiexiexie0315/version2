"""Check RosGimbal against the installed standpp bridge using a local PTY."""
import importlib.util
import math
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


def test_ros_gimbal_standpp_roundtrip():
    root = Path(__file__).resolve().parents[1]
    contract = root.parent / "standard_robot_pp_ros2/test/test_serial_bridge.py"
    spec = importlib.util.spec_from_file_location("standpp_contract", contract)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    master, slave = pty.openpty()
    tty.setraw(slave)
    os.set_blocking(master, False)
    log = tempfile.TemporaryFile(mode="w+")
    bridge_exe = Path(get_package_prefix("standard_robot_pp_ros2")) / "lib/standard_robot_pp_ros2/standard_robot_pp_ros2_node"
    bridge = subprocess.Popen([
        str(bridge_exe), "--ros-args", "-r", "__ns:=/sp_bridge_check",
        "-p", "device_name:=" + os.ttyname(slave), "-p", "baud_rate:=115200",
        "-p", "flow_control:=none", "-p", "parity:=none", "-p", 'stop_bits:="1"',
        "-p", "record_rosbag:=false", "-p", "set_detector_color:=false",
    ], stdout=log, stderr=subprocess.STDOUT)
    probe = None
    buffer = bytearray()
    navigation = []
    commands = []
    feedback = module.frame(2, struct.pack(
        "<I4f5f", 1, *(v / math.sqrt(30) for v in (1, 2, 3, 4)),
        0.2, 0.3, -0.1, -0.2, 22.))

    def pump():
        os.write(master, feedback)
        if select.select([master], [], [], 0.005)[0]:
            buffer.extend(os.read(master, 65536))
        while len(buffer) >= 4:
            if buffer[0] != 0x5A:
                del buffer[0]
                continue
            size = buffer[1] + 6
            if len(buffer) < size:
                break
            packet = bytes(buffer[:size])
            del buffer[:size]
            assert module.crc(packet[:3], 0x8C, 0xFF) == packet[3]
            assert module.crc(packet[:-2], 0x8408, 0xFFFF) == struct.unpack("<H", packet[-2:])[0]
            if packet[2] == 1:
                navigation.append(packet)
            elif packet[2] == 2:
                commands.append(packet)
        assert bridge.poll() is None, "standpp exited"

    try:
        deadline = time.monotonic() + 8
        while not navigation and time.monotonic() < deadline:
            pump()
        assert navigation, "standpp did not open the PTY"
        probe = subprocess.Popen([
            os.environ.get("SP_ROS_GIMBAL_CHECK", str(root / "build-mpc/ros_gimbal_check")), "--bridge-probe",
            "--ros-args", "-r", "__ns:=/sp_bridge_check",
        ], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, cwd=root)
        checked_fds = False
        deadline = time.monotonic() + 10
        while probe.poll() is None and time.monotonic() < deadline:
            pump()
            if not checked_fds and commands:
                links = [str(p.resolve()) for p in Path(f"/proc/{probe.pid}/fd").iterdir()]
                assert not any(p.startswith(("/dev/tty", "/dev/pts/", "/dev/gimbal")) for p in links)
                checked_fds = True
        assert probe.poll() is not None, "RosGimbal probe timed out"
        output = probe.communicate(timeout=1)[0]
        assert probe.returncode == 0, output
        for _ in range(5):
            pump()
        assert checked_fds, "Probe did not produce commands"
        assert {p[8] for p in commands} == {0, 1, 2}
        for packet in commands:
            assert len(packet) == 35
            assert all(abs(a-b) < 1e-5 for a, b in zip(
                struct.unpack_from("<6f", packet, 9), (-0.2, -0.3, -0.4, 0.1, 0.2, 0.3)))
    finally:
        for process in (probe, bridge):
            if process is None:
                continue
            if process.poll() is None:
                process.terminate()
                try:
                    process.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()
        os.close(master)
        os.close(slave)
        log.close()
