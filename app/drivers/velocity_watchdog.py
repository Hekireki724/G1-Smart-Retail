#!/usr/bin/env python3
"""Single guarded velocity source for the NavGPT-3 integration."""
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool
from single_instance import acquire


class VelocityWatchdog(Node):
    def __init__(self):
        super().__init__("g1_navgpt3_velocity_watchdog")
        self.pub = self.create_publisher(Twist, "/nav/cmd_vel_safe", 10)
        self.create_subscription(Twist, "/nav/cmd_vel_request", self.on_cmd, 10)
        self.create_subscription(Bool, "/nav/emergency_stop", self.on_emergency, 10)
        self.last = 0.0
        self.cmd = Twist()
        self.emergency = False
        self.create_timer(0.05, self.tick)

    def on_cmd(self, msg):
        safe = Twist()
        safe.linear.x = max(-0.15, min(0.15, msg.linear.x))
        safe.angular.z = max(-0.30, min(0.30, msg.angular.z))
        self.cmd = safe
        self.last = time.monotonic()

    def on_emergency(self, msg):
        if msg.data:
            self.emergency = True
            self.pub.publish(Twist())

    def tick(self):
        # The controller runs in Python alongside high-bandwidth sensor
        # callbacks. On the shared host, command updates can arrive in bursts
        # with gaps above 0.35 s even while navigation is progressing. Keep the
        # lease long enough to bridge those gaps; PlanarDrive retains its own
        # 0.35 s command lease and scan-freshness collision stop.
        fresh = not self.emergency and time.monotonic() - self.last < 0.80
        self.pub.publish(self.cmd if fresh else Twist())


if __name__ == "__main__":
    acquire("velocity_watchdog")
    rclpy.init()
    node = VelocityWatchdog()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            if rclpy.ok():
                node.pub.publish(Twist())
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
