#!/usr/bin/env python3
"""Simulated pressure sensor (screw robot in the sewage).  Gazebo has no pressure sensor, so it is computed from the ground-truth pose:
  p = p_atm + rho g (surface_z - z_sensor)  (hydrostatic, only while submerged), Gaussian noise + slow drift + unknown reference offset.
  in : odom (nav_msgs/Odometry, ground truth - sim only)
  out: pressure (sensor_msgs/FluidPressure) absolute pressure [Pa]"""
import math

import numpy as np
import rclpy
from cavus_sim.loc_core import hydrostatic_pressure
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import FluidPressure


class DepthSensor(Node):
    def __init__(self):
        super().__init__("depth_sensor")
        P = self.declare_parameter
        P("surface_z", -0.1); P("rho", 1100.0); P("p_atm", 101325.0); P("sensor_offset", [0.0, 0.0, 0.0])
        P("noise", 20.0); P("drift", 0.05); P("ref_offset", 150.0); P("rate", 20.0)
        g = lambda k: self.get_parameter(k).value
        self.g = g
        self.rng = np.random.default_rng(1)
        self.walk = 0.0
        self.t_last = 0.0
        self.pub = self.create_publisher(FluidPressure, "pressure", 10)
        self.create_subscription(Odometry, "odom", self.cb, 10)

    def cb(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if t - self.t_last < 1.0 / self.g("rate"):
            return
        dt, self.t_last = t - self.t_last, t
        q = m.pose.pose.orientation
        R2 = [2 * (q.x * q.z - q.w * q.y), 2 * (q.y * q.z + q.w * q.x), 1 - 2 * (q.x ** 2 + q.y ** 2)]          # third row of R
        off = self.g("sensor_offset")
        zs = m.pose.pose.position.z + R2[0] * off[0] + R2[1] * off[1] + R2[2] * off[2]
        self.walk += self.rng.normal(0, self.g("drift") * math.sqrt(min(dt, 1.0)))
        p = hydrostatic_pressure(zs, self.g("surface_z"), self.g("rho"), self.g("p_atm")) + self.g("ref_offset") + self.walk + self.rng.normal(0, self.g("noise"))
        o = FluidPressure()
        o.header.stamp = m.header.stamp
        o.header.frame_id = "base_link"
        o.fluid_pressure, o.variance = float(p), self.g("noise") ** 2
        self.pub.publish(o)


def main():
    rclpy.init()
    n = DepthSensor()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    rclpy.try_shutdown()
