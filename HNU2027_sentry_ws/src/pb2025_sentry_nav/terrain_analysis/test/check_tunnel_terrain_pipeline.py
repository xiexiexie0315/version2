#!/usr/bin/env python3
"""Isolated near/far perception check; starts no navigation or robot driver.

Run after building both terrain packages and sourcing install/setup.bash:
  python3 <this file>
"""
import math
import copy
import yaml
import os
from pathlib import Path
import subprocess
import tempfile
import time

# No hardware/control topics are used. All test nodes share only this isolated domain.
os.environ["ROS_DOMAIN_ID"] = "214"
os.environ["ROS_LOCALHOST_ONLY"] = "1"

import rclpy
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster


NAV_PARAMS = Path(get_package_share_directory("pb2025_nav_bringup")) / "config/simulation/nav2_params.yaml"


def run_case(name, enabled=True, rotated=False, missing_tf=False, opposite=False):
    rclpy.init()
    node = rclpy.create_node("terrain_check_" + name, namespace="/terrain_check")
    result = {}
    subscriptions = [
        node.create_subscription(
            PointCloud2, "/terrain_check/" + topic,
            lambda msg, key=topic: result.__setitem__(key, msg), 10)
        for topic in ("terrain_map", "terrain_map_ext")
    ]
    cloud_pub = node.create_publisher(PointCloud2, "/terrain_check/registered_scan", 10)
    odom_pub = node.create_publisher(Odometry, "/terrain_check/lidar_odometry", 10)
    cx, cy = (2.5, -3.5) if opposite else (-2.5, 3.5)
    angle = 0.7 if rotated else 0.0
    tx, ty, tz = (1.3, -0.8, 0.12) if rotated else (0.0, 0.0, 0.0)
    cosine, sine = math.cos(angle), math.sin(angle)

    def to_odom(x, y, z):
        x, y = x - tx, y - ty
        return (cosine*x + sine*y, -sine*x + cosine*y, z-tz)

    def to_map(x, y, z):
        return (cosine*x - sine*y + tx, sine*x + cosine*y + ty, z+tz)

    broadcaster = None
    if not missing_tf:
        broadcaster = StaticTransformBroadcaster(node)
        transform = TransformStamped()
        transform.header.frame_id = "map"
        transform.child_frame_id = "odom"
        transform.header.stamp = node.get_clock().now().to_msg()
        transform.transform.translation.x = tx
        transform.transform.translation.y = ty
        transform.transform.translation.z = tz
        transform.transform.rotation.z = math.sin(angle/2)
        transform.transform.rotation.w = math.cos(angle/2)
        broadcaster.sendTransform(transform)

    points = []
    for ix in range(49):
        for iy in range(41):
            points.append((*to_odom(cx-0.4+ix*0.025, cy-0.5+iy*0.025, 0.1005), 7.0))
    for ix in range(5):
        for iy in range(13):
            points.append((*to_odom(cx-0.1+ix*0.05, cy-0.3+iy*0.05, 0.36), 8.0))
    # Low obstacle in the opening, sidewall, and unrelated overhead object.
    for x, y, z in [(cx,cy,0.24), (cx,cy+0.44,0.36), (cx+0.6,cy,0.36)]:
        points.append((*to_odom(x,y,z), 9.0))
    fields = [
        PointField(name=axis, offset=4*i, datatype=PointField.FLOAT32, count=1)
        for i, axis in enumerate(("x", "y", "z", "intensity"))
    ]
    vehicle = to_odom(cx-1.5, cy, 0.3)
    common = [
        "--ros-args", "-r", "__ns:=/terrain_check",
        "-p", "scanVoxelSize:=0.005", "-p", "decayTime:=0.2",
        "-p", "noDecayDis:=0.0", "-p", "useSorting:=true",
        "-p", "quantileZ:=0.1", "-p", "vehicleHeight:=1.0",
        "-p", "voxelPointUpdateThre:=1", "-p", "voxelTimeUpdateThre:=0.01",
    ]
    processes = []
    with tempfile.TemporaryDirectory(prefix="terrain_pipeline_") as directory:
        logs = []
        original = yaml.safe_load(NAV_PARAMS.read_text())
        node_params = {}
        for package in ("terrain_analysis", "terrain_analysis_ext"):
            section = copy.deepcopy(original[package])
            section["ros__parameters"]["use_sim_time"] = False
            section["ros__parameters"]["ceiling_filter"]["enabled"] = enabled
            node_params["/terrain_check/" + package] = section
        parameter_file = Path(directory) / "params.yaml"
        parameter_file.write_text(yaml.safe_dump(node_params))
        try:
            for package, executable, extras in [
                ("terrain_analysis", "terrainAnalysis", [
                    "-p", "clearDyObs:=false", "-p", "minBlockPointNum:=1",
                    "-p", "maxRelZ:=1.0"]),
                ("terrain_analysis_ext", "terrainAnalysisExt", [
                    "-p", "checkTerrainConn:=false", "-p", "upperBoundZ:=1.0",
                    "-p", "localTerrainMapRadius:=0.01"]),
            ]:
                logfile = open(Path(directory) / (package + ".log"), "w")
                logs.append(logfile)
                binary = Path(get_package_prefix(package)) / "lib" / package / executable
                command = [str(binary), *common, *extras,
                           "-r", "__node:=" + package,
                           "--params-file", str(parameter_file)]
                processes.append(subprocess.Popen(command, stdout=logfile, stderr=logfile))
            deadline = time.monotonic() + 3.0
            while time.monotonic() < deadline:
                for process in processes:
                    if process.poll() is not None:
                        raise AssertionError("Terrain process exited early")
                stamp = node.get_clock().now().to_msg()
                odom = Odometry()
                odom.header = Header(stamp=stamp, frame_id="odom")
                odom.child_frame_id = "front_mid360"
                odom.pose.pose.position.x, odom.pose.pose.position.y, odom.pose.pose.position.z = vehicle
                odom.pose.pose.orientation.z = math.sin(-angle/2)
                odom.pose.pose.orientation.w = math.cos(-angle/2)
                odom_pub.publish(odom)
                cloud_pub.publish(point_cloud2.create_cloud(
                    Header(stamp=stamp, frame_id="odom"), fields, points))
                rclpy.spin_once(node, timeout_sec=0.03)
                time.sleep(0.03)
            for topic in ("terrain_map", "terrain_map_ext"):
                assert topic in result, f"{name}: no output from {topic}"
                msg = result[topic]
                assert msg.header.frame_id == "odom"
                mapped = [
                    to_map(float(p[0]), float(p[1]), float(p[2]))
                    for p in point_cloud2.read_points(msg, field_names=("x", "y", "z"),
                                                     skip_nans=True)
                ]

                def present(x, y, z):
                    return any(abs(px-x)<0.015 and abs(py-y)<0.015 and abs(pz-z)<0.006
                               for px,py,pz in mapped)

                roof = any(abs(x-cx)<0.14 and abs(y-cy)<0.38 and 0.345<z<0.375
                           for x,y,z in mapped)
                expected_roof = not enabled or missing_tf
                assert roof == expected_roof, f"{name}/{topic}: roof={roof}, expected={expected_roof}"
                assert present(cx,cy,0.24), f"{name}/{topic}: low obstacle lost"
                assert present(cx,cy+0.44,0.36), f"{name}/{topic}: sidewall lost"
                assert present(cx+0.6,cy,0.36), f"{name}/{topic}: unrelated overhead object lost"
                assert any(abs(z-0.1005)<0.006 for _,_,z in mapped), f"{name}/{topic}: floor lost"
                print(f"PASS {name}/{topic}: roof={'retained' if roof else 'excluded'}, "
                      "floor+low obstacle+sidewall+outside object retained", flush=True)
        except Exception:
            for logfile in logs:
                logfile.flush()
                print(Path(logfile.name).read_text()[-3000:], flush=True)
            raise
        finally:
            for process in processes:
                process.terminate()
            for process in processes:
                try:
                    process.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait(timeout=3)
            for logfile in logs:
                logfile.close()
            node.destroy_node()
            rclpy.shutdown()
    # Keep subscription and broadcaster objects alive through the case.
    del subscriptions, broadcaster


if __name__ == "__main__":
    assert NAV_PARAMS.exists(), NAV_PARAMS
    for args in [
        ("disabled", False, False, False, False),
        ("own_tunnel", True, False, False, False),
        ("enemy_tunnel", True, False, False, True),
        ("rotated_tf", True, True, False, False),
        ("missing_tf", True, False, True, False),
    ]:
        run_case(*args)
    print("PASS: all isolated near/far perception scenarios")
