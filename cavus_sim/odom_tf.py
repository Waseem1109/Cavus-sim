#!/usr/bin/env python3
"""Turns the (world-frame) odometry of a gazebo model into the TF  world -> <ns>/base_link ."""
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from tf2_ros import TransformBroadcaster


class OdomTf(Node):
    def __init__(self):
        super().__init__("odom_tf")
        self.declare_parameter("ns", "wheel")
        self.ns = self.get_parameter("ns").value
        self.br = TransformBroadcaster(self)
        self.create_subscription(Odometry, "odom", self.cb, 10)

    def cb(self, m):
        t = TransformStamped()
        t.header.stamp = m.header.stamp
        t.header.frame_id = "world"
        t.child_frame_id = f"{self.ns}/base_link"
        p, q = m.pose.pose.position, m.pose.pose.orientation
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = p.x, p.y, p.z
        t.transform.rotation = q
        self.br.sendTransform(t)


def main():
    rclpy.init()
    n = OdomTf()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
