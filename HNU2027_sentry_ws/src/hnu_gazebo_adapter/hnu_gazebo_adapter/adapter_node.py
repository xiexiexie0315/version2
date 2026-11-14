"""ROS facade for the measured-feedback simulation adapter."""
import math
import time
import rclpy
from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, UInt8
from .adapter_core import (AUTO, DIRECT, FOLD, HOLD, KEEP, SPIN, STOW, UNFOLD,
                           GazeboController, Command, Config, JOINTS)

class GazeboAdapterNode(Node):
    def __init__(self):
        super().__init__("gazebo_controller_adapter")
        config = Config(**{k: self.declare_parameter(k, v).value
                           for k, v in vars(Config()).items()})
        self.core = GazeboController(config)
        self.base_frame = self.declare_parameter("base_frame", "base_link").value
        self.model = self.declare_parameter("model_name", "hnu2027_sentry").value
        root = "/model/" + self.model
        self.posture = None
        self.create_subscription(Twist, "/cmd_vel", self.drive, 1)
        self.create_subscription(UInt8, "/tunnel/posture", self.set_posture, 1)
        self.create_subscription(JointState, root + "/joint_state", self.joints,
                                 qos_profile_sensor_data)
        self.create_subscription(Odometry, root + "/odometry", self.odometry,
                                 qos_profile_sensor_data)
        self.create_subscription(JointState, "/simulation/gimbal_target",
                                 self.gimbal_target, 1)
        self.drive_pub = self.create_publisher(Twist, root + "/cmd_vel", 1)
        self.joint_pubs = {j: self.create_publisher(
            Float64, root + "/joint/" + j + "/cmd_pos", 1) for j in JOINTS}
        self.wall_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(0.02, self.update, clock=self.wall_clock)

    def stamp(self, header):
        return header.stamp.sec + header.stamp.nanosec * 1e-9

    def set_posture(self, msg):
        if msg.data in (0, 1):
            self.posture = msg.data

    def drive(self, msg):
        velocity = (msg.linear.x, msg.linear.y, msg.angular.z)
        moving = any(abs(component) > 1e-6 for component in velocity)
        if self.posture == 1:
            mode, gimbal, posture = DIRECT, STOW, FOLD
        elif moving:
            mode, gimbal, posture = SPIN, AUTO, UNFOLD
        else:
            mode, gimbal = DIRECT, HOLD
            posture = KEEP if self.posture is None else UNFOLD
        self.core.receive_command(
            Command(chassis_mode=mode, gimbal_mode=gimbal, posture=posture,
                    velocity=velocity, valid=True, motion_allowed=moving),
            time.monotonic())

    def joints(self, msg):
        if len(msg.position) != len(msg.name):
            self.core.joints_at = -math.inf
            return
        self.core.receive_joints(dict(zip(msg.name, msg.position)),
                                 self.stamp(msg.header), time.monotonic())

    def odometry(self, msg):
        v = msg.twist.twist
        self.core.receive_odometry((v.linear.x, v.linear.y, v.angular.z),
                                   self.stamp(msg.header), time.monotonic())

    def gimbal_target(self, msg):
        age = self.get_clock().now().nanoseconds * 1e-9 - self.stamp(msg.header)
        if (len(msg.name) != len(msg.position) or msg.header.frame_id != self.base_frame or
                not 0 <= age <= self.core.config.command_timeout):
            return
        self.core.receive_auto_target(dict(zip(msg.name, msg.position)),
                                       time.monotonic() - age)

    def update(self):
        out = self.core.tick(time.monotonic())
        twist = Twist()
        twist.linear.x, twist.linear.y, twist.angular.z = out.drive
        self.drive_pub.publish(twist)
        for name, target in out.targets.items():
            self.joint_pubs[name].publish(Float64(data=target))


def main():
    rclpy.init()
    node = GazeboAdapterNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.drive_pub.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
