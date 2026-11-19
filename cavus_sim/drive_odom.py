#!/usr/bin/env python3
"""Wheel / drum odometry from the joint velocities (what encoders on the real robot give).
  in : joint_states (sensor_msgs/JointState)
  out: wheel_twist (geometry_msgs/TwistStamped)  v [m/s] along x, yaw rate [rad/s]
wheel robot: skid-steer kinematics with the calibrated radius / effective track (same values as the DiffDrive plugin);
screw robot: helix lead per revolution of the two drums.  Slip is NOT modelled here - the difference to the real motion is what
the sim gives you (skid steer in bends, drum slip in sewage)."""
import math

import rclpy
from cavus_sim.loc_core import screw_odometry, skid_odometry
from geometry_msgs.msg import TwistStamped
from rclpy.node import Node
from sensor_msgs.msg import JointState


class DriveOdom(Node):
    def __init__(self):
        super().__init__("drive_odom")
        P = self.declare_parameter
        P("robot", "wheel"); P("wheel_radius", 0.06204); P("wheel_sep", 0.30); P("screw_pitch", 0.24); P("half_track", 0.078)
        g = lambda k: self.get_parameter(k).value
        self.g = g
        self.pub = self.create_publisher(TwistStamped, "wheel_twist", 10)
        self.create_subscription(JointState, "joint_states", self.cb, 20)
        self.last = None

    def vel(self, m):
        """joint name -> velocity (uses the position derivative if the bridge sends no velocities)"""
        names = [n.split("::")[-1] for n in m.name]
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if len(m.velocity) == len(names):
            return dict(zip(names, m.velocity))
        pos = dict(zip(names, m.position))
        out = None
        if self.last is not None and t > self.last[0]:
            out = {k: (pos[k] - self.last[1][k]) / (t - self.last[0]) for k in pos if k in self.last[1]}
        self.last = (t, pos)
        return out

    def cb(self, m):
        v = self.vel(m)
        if not v:
            return
        try:
            if self.g("robot") == "wheel":
                wl = 0.5 * (v["wheel_fl_joint"] + v["wheel_rl_joint"]); wr = 0.5 * (v["wheel_fr_joint"] + v["wheel_rr_joint"])
                lin, yaw = skid_odometry(wl, wr, self.g("wheel_radius"), self.g("wheel_sep"))
            else:
                lin, yaw = screw_odometry(v["drum_left_joint"], v["drum_right_joint"], self.g("screw_pitch"), self.g("half_track"))
        except KeyError:
            return
        o = TwistStamped()
        o.header.stamp = m.header.stamp
        o.header.frame_id = "base_link"
        o.twist.linear.x, o.twist.angular.z = lin, yaw
        self.pub.publish(o)


def main():
    rclpy.init()
    n = DriveOdom()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    rclpy.try_shutdown()
