#!/usr/bin/env python3
"""Dead-reckoning localization (IMU + wheel/drum odometry + depth).  See loc_core.py.
  in : imu (sensor_msgs/Imu), wheel_twist (TwistStamped), pressure (FluidPressure, optional)
  out: loc/odom (nav_msgs/Odometry, frame `world`, child `<ns>/base_link`) - no TF is published (the sim's odom_tf owns world->base_link)
Parameters: init_pose [x y z yaw] = where the robot was put into the sewer (known: it is lowered through a manhole)."""
import math

import rclpy
from cavus_sim.loc_core import PipeEKF, depth_from_pressure, wrap

try:                                  # C++ EKF (about 20x faster per IMU sample), same results
    from cavus_sim._fast import PipeEKF as FastEKF
except ImportError:
    FastEKF = None
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import FluidPressure, Imu


def stamp(h):
    return h.stamp.sec + h.stamp.nanosec * 1e-9


class PipeLocalizer(Node):
    def __init__(self):
        super().__init__("pipe_localizer")
        P = self.declare_parameter
        P("ns", "wheel"); P("init_pose", [0.0, 0.0, 0.0, 0.0]); P("surface_z", -0.1); P("rho", 1100.0); P("p_ref", 101325.0)
        P("sensor_offset", [0.0, 0.0, 0.0]); P("z_sigma", 0.015); P("use_depth", True); P("speed_sigma", 0.03); P("speed_scale", 1.0); P("use_cpp", True)
        g = lambda k: self.get_parameter(k).value
        self.g = g
        self.ekf = (FastEKF if FastEKF and g("use_cpp") else PipeEKF)(tuple(g("init_pose")))
        self.get_logger().info("EKF: " + ("C++" if FastEKF and g("use_cpp") else "python"))
        self.t_imu = None
        self.gz = 0.0
        self.pub = self.create_publisher(Odometry, "loc/odom", 10)
        self.create_subscription(Imu, "imu", self.on_imu, 200)
        self.create_subscription(TwistStamped, "wheel_twist", self.on_twist, 20)
        if g("use_depth"):
            self.create_subscription(FluidPressure, "pressure", self.on_pressure, 20)
        self.n = 0

    def on_imu(self, m):
        t = stamp(m.header)
        a, w = m.linear_acceleration, m.angular_velocity
        if self.t_imu is not None:
            self.ekf.predict((w.x, w.y, w.z), (a.x, a.y, a.z), t - self.t_imu)
        self.t_imu, self.gz = t, w.z
        self.n += 1
        if self.n % 4 == 0:                       # 50 Hz output
            self.publish(m.header.stamp)

    def on_twist(self, m):
        self.ekf.update_speed(m.twist.linear.x * self.g("speed_scale"), self.g("speed_sigma"))
        if abs(m.twist.linear.x * self.g("speed_scale")) < 0.003 and abs(m.twist.angular.z) < 0.01:     # standing still: gyro z reading = gyro bias
            self.ekf.update_still(self.gz)

    def on_pressure(self, m):
        depth = depth_from_pressure(m.fluid_pressure, self.g("p_ref"), self.g("rho"))
        zs = self.g("surface_z") - depth                           # world height of the sensor
        ph, th = self.ekf.roll, self.ekf.pitch
        o = self.g("sensor_offset")
        # height of the base link = sensor height minus the (rotated) lever arm
        lever_z = -math.sin(th) * o[0] + math.sin(ph) * math.cos(th) * o[1] + math.cos(ph) * math.cos(th) * o[2]
        self.ekf.update_z(zs - lever_z, self.g("z_sigma"))

    def publish(self, st):
        x, y, z, yaw, pitch, roll = self.ekf.pose
        o = Odometry()
        o.header.stamp = st
        o.header.frame_id = "world"
        o.child_frame_id = f"{self.g('ns')}/base_link"
        o.pose.pose.position.x, o.pose.pose.position.y, o.pose.pose.position.z = float(x), float(y), float(z)
        cy, sy, cp, sp, cr, sr = math.cos(yaw / 2), math.sin(yaw / 2), math.cos(pitch / 2), math.sin(pitch / 2), math.cos(roll / 2), math.sin(roll / 2)
        q = o.pose.pose.orientation
        q.w, q.x = cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy
        q.y, q.z = cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy
        P = self.ekf.P
        o.pose.covariance[0], o.pose.covariance[7], o.pose.covariance[14], o.pose.covariance[35] = P[0, 0], P[1, 1], P[2, 2], P[3, 3]
        o.twist.twist.linear.x = float(self.ekf.x[4])
        self.pub.publish(o)


def main():
    rclpy.init()
    n = PipeLocalizer()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    rclpy.try_shutdown()
