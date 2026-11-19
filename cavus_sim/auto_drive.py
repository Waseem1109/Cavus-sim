#!/usr/bin/env python3
"""Demo driver: runs a robot up and down its pipe at constant speed, holding the pipe heading.
   in: odom (nav_msgs/Odometry, world frame)    out: cmd_vel (geometry_msgs/Twist)"""
import math

import rclpy
from cavus_sim.path_follow import Path, steer
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node


class AutoDrive(Node):
    def __init__(self):
        super().__init__("auto_drive")
        self.declare_parameter("speed", 0.2)
        self.declare_parameter("x_min", -12.8)
        self.declare_parameter("x_max", 12.8)
        self.declare_parameter("start_delay", 4.0)
        self.declare_parameter("path_file", "")      # pipe centre line (JSON); empty = straight pipe along +x
        self.declare_parameter("steer", True)        # False: only drive forward/back along the path (screw_drive does the steering)
        self.declare_parameter("end_margin", 0.9)
        self.v = self.get_parameter("speed").value
        self.x_min = self.get_parameter("x_min").value
        self.x_max = self.get_parameter("x_max").value
        self.dir = 1.0
        pf = self.get_parameter("path_file").value
        self.path = Path.load(pf) if pf else None
        self.steer = self.get_parameter("steer").value
        self.margin = self.get_parameter("end_margin").value
        self.pub = self.create_publisher(Twist, "cmd_vel", 10)
        self.create_subscription(Odometry, "odom", self.cb, 10)
        self.t0 = self.get_clock().now()
        self.get_logger().info("auto drive active; publish to cmd_vel yourself with autonomous:=false")

    def cb(self, m):
        if (self.get_clock().now() - self.t0).nanoseconds * 1e-9 < self.get_parameter("start_delay").value:
            return
        x = m.pose.pose.position.x
        q = m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        if self.path is not None:
            w, sp, e, py = steer(self.path, x, m.pose.pose.position.y, yaw, self.dir, v=self.v * self.dir)
            if sp > self.path.s_max - self.margin:
                self.dir = -1.0
            elif sp < self.path.s_min + self.margin:
                self.dir = 1.0
            c = Twist()
            c.linear.x = self.v * self.dir
            c.angular.z = w if self.steer else 0.0
            self.pub.publish(c)
            return
        if x > self.x_max:
            self.dir = -1.0                      # reverse back down the pipe, still facing +x
        elif x < self.x_min:
            self.dir = 1.0
        c = Twist()
        c.linear.x = self.v * self.dir
        c.angular.z = max(-0.6, min(0.6, -1.5 * yaw))      # hold the pipe heading
        self.pub.publish(c)


def main():
    rclpy.init()
    n = AutoDrive()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
