#!/usr/bin/env python3
"""Sim-only check: compares loc/odom with the ground-truth odom and logs the error every 10 s.
  out: loc/error      (Vector3) x = horizontal error [m], y = z error [m], z = yaw error [rad]
       loc/truth_xyz  (Vector3) ideal x y z      loc/est_xyz (Vector3) estimated x y z      (plot both in rqt_plot / PlotJuggler)
       loc/path_truth, loc/path_est (nav_msgs/Path, frame world) green = ideal, red = estimate in RViz
  param csv: file name to also log  t,truth x y z yaw, est x y z yaw  (plot with tools/plot_loc_csv.py)"""
import math

import rclpy
from cavus_sim.loc_core import wrap
from geometry_msgs.msg import Vector3
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class LocEval(Node):
    def __init__(self):
        super().__init__("loc_eval")
        self.declare_parameter("csv", "")
        self.truth = None
        self.pt = self.create_publisher(Vector3, "loc/truth_xyz", 10)
        self.pe = self.create_publisher(Vector3, "loc/est_xyz", 10)
        self.path_t, self.path_e = Path(), Path()
        self.path_t.header.frame_id = self.path_e.header.frame_id = "world"
        self.pp_t = self.create_publisher(Path, "loc/path_truth", 1)
        self.pp_e = self.create_publisher(Path, "loc/path_est", 1)
        self.csv = open(self.get_parameter("csv").value, "w") if self.get_parameter("csv").value else None
        if self.csv:
            self.csv.write("t,tx,ty,tz,tyaw,ex,ey,ez,eyaw\n")
        self.create_timer(0.5, self.pub_paths)
        self.n = 0
        self.pub = self.create_publisher(Vector3, "loc/error", 10)
        self.create_subscription(Odometry, "odom", lambda m: setattr(self, "truth", m), 10)
        self.create_subscription(Odometry, "loc/odom", self.cb, 10)
        self.t_log = 0.0
        self.max_h = 0.0

    def pub_paths(self):
        now = self.get_clock().now().to_msg()
        self.path_t.header.stamp = self.path_e.header.stamp = now
        self.pp_t.publish(self.path_t)
        self.pp_e.publish(self.path_e)

    def cb(self, m):
        if self.truth is None:
            return
        p, q = self.truth.pose.pose.position, self.truth.pose.pose.orientation
        e = m.pose.pose.position
        eh = math.hypot(e.x - p.x, e.y - p.y)
        v = Vector3(x=eh, y=e.z - p.z, z=wrap(yaw_of(m.pose.pose.orientation) - yaw_of(q)))
        self.pub.publish(v)
        self.pt.publish(Vector3(x=p.x, y=p.y, z=p.z))
        self.pe.publish(Vector3(x=e.x, y=e.y, z=e.z))
        self.n += 1
        if self.n % 5 == 0:                                   # 10 Hz path poses, last 6000 kept
            for path, pos in ((self.path_t, p), (self.path_e, e)):
                ps = PoseStamped()
                ps.header.frame_id, ps.header.stamp = "world", m.header.stamp
                ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = pos.x, pos.y, pos.z
                ps.pose.orientation.w = 1.0
                path.poses.append(ps)
                del path.poses[:-6000]
        if self.csv and self.n % 5 == 0:
            t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            self.csv.write(f"{t:.3f},{p.x:.4f},{p.y:.4f},{p.z:.4f},{yaw_of(q):.4f},{e.x:.4f},{e.y:.4f},{e.z:.4f},{yaw_of(m.pose.pose.orientation):.4f}\n")
            self.csv.flush()
        self.max_h = max(self.max_h, eh)
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if t - self.t_log > 10.0:
            self.t_log = t
            self.get_logger().info(f"loc error: horizontal {eh:.2f} m (max {self.max_h:.2f}), z {v.y*100:.1f} cm, yaw {math.degrees(v.z):.1f} deg")


def main():
    rclpy.init()
    n = LocEval()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    rclpy.try_shutdown()
