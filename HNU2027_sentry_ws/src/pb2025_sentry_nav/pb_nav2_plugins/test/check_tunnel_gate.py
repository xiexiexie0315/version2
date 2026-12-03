#!/usr/bin/env python3
"""Exercise real costmaps and the original Theta* planner without moving a robot.

Build pb_rm_interfaces, pb_nav2_plugins and pb2025_nav_bringup, source the
workspace, then run this file. Uses isolated localhost ROS domain 216.
"""
import math
import os
from pathlib import Path
import subprocess
import tempfile
import time
import uuid

os.environ["ROS_DOMAIN_ID"] = "216"
os.environ["ROS_LOCALHOST_ONLY"] = "1"

import yaml
import rclpy
from rclpy.action import ActionClient
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from geometry_msgs.msg import TransformStamped, PoseStamped
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState
from nav2_msgs.action import ComputePathToPose
from nav2_msgs.srv import GetCostmap, ClearEntireCostmap
from pb_rm_interfaces.msg import TunnelGateCmd, TunnelGateState
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster

NS = "/gate_check"
NAV = Path(get_package_share_directory("pb2025_nav_bringup"))


def main():
    original = yaml.safe_load((NAV / "config/simulation/nav2_params.yaml").read_text())
    values = {
        NS + "/map_server": {"ros__parameters": {
            "use_sim_time": False, "yaml_filename": str(NAV/"map/simulation/rmul_2027_3v3.yaml"),
            "topic_name": "map", "frame_id": "map"}},
        NS + "/planner_server": original["planner_server"],
        NS + "/controller_server": original["controller_server"],
    }
    values[NS+"/planner_server"]["ros__parameters"]["use_sim_time"] = False
    values[NS+"/controller_server"]["ros__parameters"]["use_sim_time"] = False
    for kind in ("global_costmap", "local_costmap"):
        params = original[kind][kind]["ros__parameters"]
        params["use_sim_time"] = False
        params["always_send_full_costmap"] = True
        params["tunnel_gate_layer"]["command_topic"] = NS + "/tunnel_gate/cmd"
        params["static_layer"]["map_topic"] = NS + "/map"
        source = "terrain_map_ext" if kind == "global_costmap" else "terrain_map"
        params["intensity_voxel_layer"][source]["topic"] = NS + "/terrain"
        values[NS+"/"+kind+"/"+kind] = {"ros__parameters": params}

    rclpy.init()
    node = rclpy.create_node("gate_validation", namespace=NS)
    states = {}
    subscriptions = [
        node.create_subscription(
            TunnelGateState, NS+"/"+kind+"/tunnel_gate/state",
            lambda msg, key=kind: states.__setitem__((key,msg.tunnel_id), msg),
            rclpy.qos.QoSProfile(depth=10, durability=rclpy.qos.DurabilityPolicy.TRANSIENT_LOCAL))
        for kind in ("global_costmap", "local_costmap")
    ]
    gate_pub = node.create_publisher(TunnelGateCmd, NS+"/tunnel_gate/cmd", 10)
    terrain = node.create_publisher(PointCloud2, NS+"/terrain", 10)
    fields = [PointField(name=name, offset=i*4, datatype=PointField.FLOAT32, count=1)
              for i,name in enumerate(("x","y","z","intensity"))]
    transforms = StaticTransformBroadcaster(node)
    map_to_odom = TransformStamped()
    map_to_odom.header.frame_id = "map"
    map_to_odom.child_frame_id = "odom"
    map_to_odom.transform.translation.x = 0.3
    map_to_odom.transform.translation.y = -0.2
    angle = 0.4
    cosine,sine = math.cos(angle),math.sin(angle)
    map_to_odom.transform.rotation.z = math.sin(angle/2)
    map_to_odom.transform.rotation.w = math.cos(angle/2)
    odom_to_robot = TransformStamped()
    odom_to_robot.header.frame_id = "odom"
    odom_to_robot.child_frame_id = "upper_platform_fake"
    dx,dy = -4.0-0.3,3.5+0.2
    odom_to_robot.transform.translation.x = cosine*dx+sine*dy
    odom_to_robot.transform.translation.y = -sine*dx+cosine*dy
    odom_to_robot.transform.rotation.w = 1.0
    robot_to_lidar = TransformStamped()
    robot_to_lidar.header.frame_id = "upper_platform_fake"
    robot_to_lidar.child_frame_id = "front_mid360"
    robot_to_lidar.transform.translation.z = 0.2
    robot_to_lidar.transform.rotation.w = 1.0
    transforms.sendTransform([map_to_odom,odom_to_robot,robot_to_lidar])
    processes,logs = [],[]
    obstacles = []

    def tick():
        stamp = node.get_clock().now().to_msg()
        terrain.publish(point_cloud2.create_cloud(Header(stamp=stamp,frame_id="map"),
                                                 fields,obstacles))
        rclpy.spin_once(node,timeout_sec=0.03)
        assert all(p.poll() is None for p in processes), "Nav2 test process exited"

    def wait(predicate,seconds=8):
        deadline = time.monotonic()+seconds
        while time.monotonic()<deadline:
            tick()
            if predicate():
                return
        raise AssertionError("Timed out waiting for condition")

    def service(name,kind,request):
        client = node.create_client(kind,NS+name)
        try:
            assert client.wait_for_service(timeout_sec=8), NS+name
            future = client.call_async(request)
            wait(future.done)
            return future.result()
        finally:
            node.destroy_client(client)

    def transition(name,transition_id):
        request=ChangeState.Request()
        request.transition.id=transition_id
        assert service(name+"/change_state",ChangeState,request).success,name

    def gate(which,opened):
        request_id=uuid.uuid4().hex
        command=TunnelGateCmd(request_id=request_id,tunnel_id=which,open=opened)
        wait(lambda:gate_pub.get_subscription_count()>=2)
        gate_pub.publish(command)
        wait(lambda: all(
            (kind,which) in states and states[kind,which].request_id==request_id and
            states[kind,which].accepted and states[kind,which].applied and
            states[kind,which].applied_request_id==request_id and
            states[kind,which].requested_revision==states[kind,which].applied_revision and
            states[kind,which].open==opened
            for kind in ("global_costmap","local_costmap")))
        revisions={kind:states[kind,which].requested_revision
                   for kind in ("global_costmap","local_costmap")}
        gate_pub.publish(command)
        deadline=time.monotonic()+0.3
        while time.monotonic()<deadline:
            tick()
        assert all(states[kind,which].requested_revision==revision
                   for kind,revision in revisions.items())

    def maps():
        return {kind:service("/"+kind+"/get_costmap",GetCostmap,GetCostmap.Request()).map
                for kind in ("global_costmap","local_costmap")}

    def cell(grid,x,y):
        if grid.header.frame_id=="odom":
            x,y=cosine*(x-0.3)+sine*(y+0.2),-sine*(x-0.3)+cosine*(y+0.2)
        else:
            assert grid.header.frame_id=="map",grid.header.frame_id
        meta=grid.metadata
        ix=int((x-meta.origin.position.x)/meta.resolution)
        iy=int((y-meta.origin.position.y)/meta.resolution)
        assert 0<=ix<meta.size_x and 0<=iy<meta.size_y,(x,y,meta)
        return grid.data[iy*meta.size_x+ix]

    def plan():
        action=ActionClient(node,ComputePathToPose,NS+"/compute_path_to_pose")
        assert action.wait_for_server(timeout_sec=8)
        goal=ComputePathToPose.Goal()
        goal.planner_id="GridBased"
        goal.use_start=True
        for pose,x in [(goal.start,-4.0),(goal.goal,-1.8)]:
            pose.header.frame_id="map"
            pose.header.stamp=node.get_clock().now().to_msg()
            pose.pose.position.x=x;pose.pose.position.y=3.5
            pose.pose.orientation.w=1.0
        future=action.send_goal_async(goal)
        wait(future.done)
        handle=future.result()
        assert handle.accepted
        future=handle.get_result_async()
        wait(future.done)
        wrapped=future.result()
        action.destroy()
        assert wrapped.status==4,wrapped
        return wrapped.result.path

    def touches_gate(path):
        # Densify every segment; Theta* paths need not contain a point at the slab.
        for first,second in zip(path.poses,path.poses[1:]):
            a,b=first.pose.position,second.pose.position
            steps=max(1,int(math.hypot(a.x-b.x,a.y-b.y)/0.01)+1)
            for i in range(steps+1):
                ratio=i/steps
                x,y=a.x+(b.x-a.x)*ratio,a.y+(b.y-a.y)*ratio
                if -2.65<=x<=-2.35 and 3.10<=y<=3.90:
                    return True
        return False

    with tempfile.TemporaryDirectory(prefix="tunnel_gate_check_") as directory:
        params=Path(directory)/"params.yaml"
        params.write_text(yaml.safe_dump(values))
        try:
            for package,binary,name,namespace in [
                ("nav2_map_server","map_server","map_server",NS),
                ("nav2_planner","planner_server","planner_server",NS),
                ("nav2_controller","controller_server","controller_server",NS)]:
                log=open(Path(directory)/(name+".log"),"w");logs.append(log)
                executable=Path(get_package_prefix(package))/"lib"/package/binary
                processes.append(subprocess.Popen([str(executable),"--ros-args",
                    "-r","__node:="+name,"-r","__ns:="+namespace,
                    "--params-file",str(params)],stdout=log,stderr=log))
            for name in ("/map_server","/planner_server","/controller_server"):
                transition(name,Transition.TRANSITION_CONFIGURE)
                transition(name,Transition.TRANSITION_ACTIVATE)
            wait(lambda: all((kind,gate_id) in states and states[kind,gate_id].applied
                             for kind in ("global_costmap","local_costmap")
                             for gate_id in ("own_tunnel","enemy_tunnel")))
            initial=maps()
            assert all(cell(grid,-2.5,3.5)==254 for grid in initial.values())
            assert cell(initial["global_costmap"],2.5,-3.5)==254
            closed=plan()
            assert not touches_gate(closed)
            print("PASS startup: both gates closed; original Theta* produces a bypass path",flush=True)

            gate("own_tunnel",True)
            opened=maps()
            assert all(cell(grid,-2.5,3.5)<253 for grid in opened.values())
            assert cell(opened["global_costmap"],2.5,-3.5)==254
            direct=plan()
            assert touches_gate(direct)
            print("PASS open own_tunnel: global+local applied; enemy stays closed; "
                  "original single-goal Theta* crosses the opening",flush=True)

            obstacles[:]=[(-2.5,3.5,0.2,0.2)]
            wait(lambda: all(cell(grid,-2.5,3.5)==254 for grid in maps().values()))
            gate("own_tunnel",False)
            gate("own_tunnel",True)
            assert all(cell(grid,-2.5,3.5)==254 for grid in maps().values())
            print("PASS opening never clears a real terrain obstacle inside the gate",flush=True)
            obstacles.clear()
            wait(lambda: all(cell(grid,-2.5,3.5)<253 for grid in maps().values()))

            gate("own_tunnel",False)
            for kind in ("global_costmap","local_costmap"):
                service("/"+kind+"/clear_entirely_"+kind,ClearEntireCostmap,
                        ClearEntireCostmap.Request())
            wait(lambda: all(cell(grid,-2.5,3.5)==254 for grid in maps().values()))
            assert not touches_gate(plan())
            print("PASS close again and clear-costmap recovery retain the barrier",flush=True)

            # Move only the test TF to exercise a rolling local window on the
            # other half. No controller action is submitted.
            dx,dy=1.0-0.3,-3.5+0.2
            odom_to_robot.transform.translation.x=cosine*dx+sine*dy
            odom_to_robot.transform.translation.y=-sine*dx+cosine*dy
            transforms.sendTransform([map_to_odom,odom_to_robot,robot_to_lidar])
            def rolled_to_enemy():
                grid=service("/local_costmap/get_costmap",GetCostmap,GetCostmap.Request()).map
                try:
                    return cell(grid,2.5,-3.5)==254
                except AssertionError:
                    return False
            wait(rolled_to_enemy)
            gate("enemy_tunnel",True)
            other=maps()
            assert all(cell(grid,2.5,-3.5)<253 for grid in other.values())
            assert cell(other["global_costmap"],-2.5,3.5)==254
            gate("enemy_tunnel",False)
            assert all(cell(grid,2.5,-3.5)==254 for grid in maps().values())
            print("PASS rolling local map and enemy_tunnel independent open/close",flush=True)

            request_id=uuid.uuid4().hex
            gate_pub.publish(TunnelGateCmd(
                request_id=request_id,tunnel_id="not_a_tunnel",open=True))
            wait(lambda:all(
                (kind,"not_a_tunnel") in states and
                states[kind,"not_a_tunnel"].request_id==request_id and
                not states[kind,"not_a_tunnel"].accepted
                for kind in ("global_costmap","local_costmap")))
            print("PASS unknown gate id rejected",flush=True)
            print("PASS: isolated map/planning tests complete; no robot motion or hardware nodes",flush=True)
        except Exception:
            for log in logs:
                log.flush()
                print("\n"+log.name+"\n"+Path(log.name).read_text()[-4500:],flush=True)
            raise
        finally:
            for process in processes:process.terminate()
            for process in processes:
                try:process.wait(timeout=3)
                except subprocess.TimeoutExpired:process.kill();process.wait(timeout=3)
            for log in logs:log.close()
            node.destroy_node();rclpy.shutdown()
    del subscriptions,transforms


if __name__=="__main__":
    main()
