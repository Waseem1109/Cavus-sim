#!/usr/bin/env python3
"""Propulsion of the screw-drum robot in viscous sewage.

Gazebo has no screw/flight-thrust model, so the thrust of the two helical drums is applied as forces on the drum links
(ApplyLinkWrench world plugin) while the drums are spun visually with JointController.

  in : cmd_vel (geometry_msgs/Twist)   linear.x [m/s] along the robot, angular.z [rad/s]
  in : odom    (nav_msgs/Odometry)     world-frame pose of the robot (used for the velocity feedback)
  out: drum_left/cmd_vel, drum_right/cmd_vel (std_msgs/Float64)  drum angular velocity for gazebo

Force law:  F_total = D*v_cmd + Kp*(v_cmd - v)    (D = linear drag coefficient used in the SDF, so the feed-forward
            term alone holds v_cmd in steady state), split left/right for yaw.
Needs the gazebo python bindings (python3-gz-transport13, python3-gz-msgs10) to publish the wrench.
"""
import math
import time

import numpy as np
import rclpy
from cavus_sim.path_follow import Path, wrap
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Float64

try:
    from gz.msgs10.entity_wrench_pb2 import EntityWrench
    from gz.msgs10.entity_pb2 import Entity
    from gz.transport13 import Node as GzNode
    HAVE_GZ = True
except Exception as _e:                              # pragma: no cover
    HAVE_GZ = False
    GZ_ERR = repr(_e)

try:                                                # fallback path: ROS message bridged by ros_gz_bridge (newer ros_gz only)
    from ros_gz_interfaces.msg import EntityWrench as RosEntityWrench
    HAVE_ROS_EW = True
except Exception:                                   # pragma: no cover
    HAVE_ROS_EW = False


def quat_rot(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class ScrewDrive(Node):
    def __init__(self):
        super().__init__("screw_drive")
        P = self.declare_parameter
        P("world", "cavus_sewer"); P("model", "cavus_screw")
        P("drag_lin", 12.0); P("drag_yaw", 1.0)
        P("kp_lin", 30.0); P("kp_yaw", 2.0)
        P("pitch", 0.24)                   # screw lead [m/rev]
        P("left_sign", 1.0)                # drum direction sign; the mesh-based guess (-1) made the robot drive backwards, so flipped
        P("half_track", 0.078)             # y distance of the drums from the centre line
        P("max_force", 60.0)
        P("align_yaw", 0.0)                 # pipe axis heading in the world frame [rad]; the robot is held parallel to the pipe
        P("kp_align", 6.0)                 # N m per rad of heading error
        P("path_file", "")                 # pipe centre line (JSON) for curved pipes: heading and lateral position follow it
        P("kp_cross", 2.5)                 # heading offset [rad] per metre of lateral error (path mode)
        P("step_dt", 0.002)                # gazebo physics step: ApplyLinkWrench applies each message for ONE step only
        P("kp_level", 25.0)                # N m per rad: restoring torque against pitch and roll
        g = lambda k: self.get_parameter(k).value
        self.g = g
        self.bl = g("half_track")
        self.k_l = g("left_sign") * 2 * math.pi / g("pitch")      # drum rad/s per m/s of travel
        self.k_r = -self.k_l
        pf = g("path_file")
        self.path = Path.load(pf) if pf else None
        self.t_apply = None
        self.cmd = (0.0, 0.0)
        self.cmd_t = 0.0
        self.prev = None
        self.v = 0.0
        self.w = 0.0
        self.yaw = 0.0
        self.pose = None
        self.pub_l = self.create_publisher(Float64, "drum_left/cmd_vel", 10)
        self.pub_r = self.create_publisher(Float64, "drum_right/cmd_vel", 10)
        self.create_subscription(Twist, "cmd_vel", self.on_cmd, 10)
        self.create_subscription(Odometry, "odom", self.on_odom, 10)
        self.gz_pub = None
        self.ros_pub = None
        if HAVE_GZ:
            self.gz_node = GzNode()
            self.gz_pub = self.gz_node.advertise(f"/world/{g('world')}/wrench", EntityWrench)
        elif HAVE_ROS_EW:
            self.ros_pub = self.create_publisher(RosEntityWrench, f"/world/{g('world')}/wrench", 10)
            self.get_logger().warn("gz python bindings missing -> using the ros_gz_bridge EntityWrench path (needs the 'wrench_bridge' node to run)")
        else:
            self.get_logger().error("gz python bindings missing (sudo apt install python3-gz-transport13 python3-gz-msgs10) "
                                    f"and ros_gz_interfaces/EntityWrench not available - drums will spin but no thrust is applied. Import error: {GZ_ERR}")
        self.create_timer(0.02, self.step)

    def on_cmd(self, m):
        self.cmd = (m.linear.x, m.angular.z)
        self.cmd_t = time.monotonic()

    def on_odom(self, m):
        p = m.pose.pose.position
        q = m.pose.pose.orientation
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        pos = np.array([p.x, p.y, p.z])
        R = quat_rot((q.x, q.y, q.z, q.w))
        yaw = math.atan2(R[1, 0], R[0, 0])
        if self.prev is not None and t > self.prev[0]:
            dt = t - self.prev[0]
            vb = R.T @ ((pos - self.prev[1]) / dt)
            wz = ((yaw - self.prev[2] + math.pi) % (2 * math.pi) - math.pi) / dt
            a = 0.35
            self.v += a * (vb[0] - self.v)
            self.w += a * (wz - self.w)
        self.prev = (t, pos, yaw)
        self.yaw = yaw
        self.pose = R

    def apply(self, link, f_world, tq_world=(0.0, 0.0, 0.0)):
        if self.gz_pub is None:
            m = RosEntityWrench()
            m.entity.name = f"{self.g('model')}::{link}"
            m.entity.type = 3                           # LINK
            m.wrench.force.x, m.wrench.force.y, m.wrench.force.z = map(float, f_world)
            m.wrench.torque.x, m.wrench.torque.y, m.wrench.torque.z = map(float, tq_world)
            self.ros_pub.publish(m)
            return
        m = EntityWrench()
        m.entity.name = f"{self.g('model')}::{link}"
        m.entity.type = Entity.LINK
        m.wrench.force.x, m.wrench.force.y, m.wrench.force.z = map(float, f_world)
        m.wrench.torque.x, m.wrench.torque.y, m.wrench.torque.z = map(float, tq_world)
        self.gz_pub.publish(m)

    def step(self):
        v_c, w_c = self.cmd if time.monotonic() - self.cmd_t < 0.5 else (0.0, 0.0)
        # drum speeds (visual + helix sign): left drum is on +y so it moves slower when turning left
        v_l, v_r = v_c - w_c * self.bl, v_c + w_c * self.bl
        self.pub_l.publish(Float64(data=self.k_l * v_l))
        self.pub_r.publish(Float64(data=self.k_r * v_r))
        if (self.gz_pub is None and self.ros_pub is None) or self.pose is None:
            return
        F = self.g("drag_lin") * v_c + self.g("kp_lin") * (v_c - self.v)
        T = self.g("drag_yaw") * w_c + self.g("kp_yaw") * (w_c - self.w)           # N m about z
        if abs(w_c) < 0.05:                                              # no turn requested -> stay parallel to the pipe
            if self.path is not None and self.prev is not None:
                _s, e_lat, py = self.path.project(self.prev[1][0], self.prev[1][1])
                des = max(-0.35, min(0.35, -self.g("kp_cross") * e_lat * (1.0 if v_c >= 0 else -1.0)))
                err = wrap(self.yaw - py - des)
            else:
                err = (self.yaw - self.g("align_yaw") + math.pi) % (2 * math.pi) - math.pi
            T += -self.g("kp_align") * err
        mx = self.g("max_force")
        F = max(-2 * mx, min(2 * mx, F))
        ex = self.pose[:, 0]
        # The thrust is applied on the base link (same point as the hydrodynamic drag) instead of at the drum axes, so the
        # thrust/drag couple does not pitch the robot.  Yaw torque T replaces the left/right force difference.
        R = self.pose
        pitch = math.asin(max(-1.0, min(1.0, -R[2, 0])))
        roll = math.atan2(R[2, 1], R[2, 2])
        kl = self.g("kp_level")
        tq = (-kl * roll, -kl * pitch, T)          # keep the hull level: no pitch, no roll
        # ApplyLinkWrench applies a message for a single physics step, so to get the commanded AVERAGE force the amplitude is scaled by
        # (time between messages) / (physics step).  Measured on the (sim) clock so it also holds at real-time factors < 1.
        now = self.get_clock().now().nanoseconds * 1e-9
        scale = 1.0 if self.t_apply is None else max(1.0, min(100.0, (now - self.t_apply) / self.g("step_dt")))
        self.t_apply = now
        self.apply("base", F * scale * ex, tuple(q * scale for q in tq))


def main():
    rclpy.init()
    n = ScrewDrive()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
