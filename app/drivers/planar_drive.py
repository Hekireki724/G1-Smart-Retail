#!/usr/bin/env python3
"""Map guarded body twist to the G1 planar proxy."""
import argparse
import json
import math
import os
from pathlib import Path
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Float64
from single_instance import acquire


class PlanarDrive(Node):
    def __init__(self, spawn_yaw, command_topic="/nav/cmd_vel_safe",
                 max_linear=0.16, max_angular=0.35, hold_last_command=False):
        super().__init__("g1_navgpt3_planar_drive")
        self.twist = Twist()
        self.command_time = 0.0
        self.command_topic = command_topic
        self.max_linear = float(max_linear)
        self.max_angular = float(max_angular)
        self.hold_last_command = bool(hold_last_command)
        manifest = json.loads((Path(__file__).resolve().parent.parent/'data/manifest.json').read_text())
        self.clearance_m = float(manifest['robot']['required_clearance_m'])
        self.emergency = False
        self.odom = None
        self.odom_time = 0.0
        self.scan = None
        self.scan_time = 0.0
        self.spawn_yaw = spawn_yaw
        self.create_subscription(Twist, self.command_topic, self.on_command,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_subscription(Bool, "/nav/emergency_stop", self.on_emergency, 10)
        self.create_subscription(Odometry, "/odom", self.on_odom,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_subscription(
            LaserScan, "/nav/scan", self.on_scan, qos_profile_sensor_data)
        self.pubs = [
            self.create_publisher(Float64, "/nav/planar_" + axis + "_cmd", 10)
            for axis in ("x", "y", "yaw")
        ]
        self.blocked_pub = self.create_publisher(Bool, "/nav/obstacle_blocked", 10)
        self.clearance_pub = self.create_publisher(Float64, "/nav/front_clearance", 10)
        self.create_timer(0.04, self.tick)

    def on_command(self, msg):
        self.twist = msg if not self.emergency else Twist()
        self.command_time = time.monotonic()

    def on_emergency(self, msg):
        self.emergency = bool(msg.data)
        if self.emergency:
            self.twist = Twist()

    def on_odom(self, msg):
        self.odom = msg
        self.odom_time = time.monotonic()

    def on_scan(self, msg):
        self.scan = msg
        self.scan_time = time.monotonic()

    def front_clearance(self):
        if self.scan is None or time.monotonic() - self.scan_time > 2.5:
            return None
        values = [
            distance for i, distance in enumerate(self.scan.ranges)
            if abs(self.scan.angle_min + i * self.scan.angle_increment) < math.radians(38)
            and math.isfinite(distance) and distance >= self.scan.range_min
        ]
        return min(values) if values else self.scan.range_max

    def tick(self):
        fresh = (
            self.odom is not None
            and time.monotonic() - self.odom_time < 2.5
            and time.monotonic() - self.command_time < 1.5
            and not self.emergency
        )
        if fresh:
            q = self.odom.pose.pose.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                             1 - 2 * (q.y * q.y + q.z * q.z))
            forward = max(-self.max_linear, min(self.max_linear, self.twist.linear.x))
            turn = max(-self.max_angular, min(self.max_angular, self.twist.angular.z))
            clearance = self.front_clearance()
            blocked = forward > 0 and (clearance is None or clearance < self.clearance_m)
            if blocked:
                forward = 0.0
            axis_heading = yaw - self.spawn_yaw
            values = [
                forward * math.cos(axis_heading),
                forward * math.sin(axis_heading),
                turn,
            ]
        else:
            values = [0.0, 0.0, 0.0]
            clearance = self.front_clearance()
            blocked = False
        self.blocked_pub.publish(Bool(data=blocked))
        self.clearance_pub.publish(Float64(
            data=clearance if clearance is not None else -1.0))
        for pub, value in zip(self.pubs, values):
            msg = Float64()
            msg.data = value
            pub.publish(msg)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--spawn-yaw", type=float, default=0.0)
    parser.add_argument("--command-topic", default="/nav/cmd_vel_safe")
    parser.add_argument("--max-linear", type=float, default=0.16)
    parser.add_argument("--max-angular", type=float, default=0.35)
    parser.add_argument("--hold-last-command", action="store_true")
    args = parser.parse_args()
    acquire("planar_drive")
    rclpy.init()
    node = PlanarDrive(
        args.spawn_yaw,
        command_topic=args.command_topic,
        max_linear=args.max_linear,
        max_angular=args.max_angular,
        hold_last_command=args.hold_last_command,
    )
    print(
        f"[planar_drive] topic={args.command_topic} hold_last={args.hold_last_command} "
        f"max_linear={args.max_linear} max_angular={args.max_angular}",
        flush=True,
    )
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            if rclpy.ok():
                for pub in node.pubs:
                    pub.publish(Float64(data=0.0))
        except Exception:
            pass
        try:
            node.destroy_node()
        except Exception:
            pass
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass
