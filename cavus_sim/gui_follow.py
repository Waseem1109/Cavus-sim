#!/usr/bin/env python3
"""Keeps the Gazebo GUI camera behind a robot (chase camera).

Uses the Gazebo GUI service /gui/move_to/pose (gz.msgs.GUICamera) with the robot pose from <ns>/odom, so the
camera always sits `dist` metres behind the robot (along its heading) and `height` metres above it, looking at it.
Free mouse control of the Gazebo camera is overridden while this node runs (use follow:=none to disable).
"""
import math
import shutil
import subprocess
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node

try:
    from gz.msgs10.boolean_pb2 import Boolean
    from gz.msgs10.gui_camera_pb2 import GUICamera
    from gz.transport13 import Node as GzNode
    HAVE_GZ = True
except Exception as _e:                              # keep the reason, it is printed at start-up
    HAVE_GZ = False
    GZ_ERR = repr(_e)


class GuiFollow(Node):
    def __init__(self):
        super().__init__("gui_follow")
        self.declare_parameter("dist", 1.2)
        self.declare_parameter("height", 0.4)
        self.declare_parameter("look_height", 0.0)      # height above the robot that the camera looks at
        self.declare_parameter("rate", 20.0)
        self.pose = None
        self.cam = None
        self.last = 0.0
        self.proc = None
        self.gz = GzNode() if HAVE_GZ else None
        if not HAVE_GZ:
            self.get_logger().warn(f"gz python bindings missing ({GZ_ERR}): falling back to the 'gz service' CLI (4 Hz, jerky). "
                                   "sudo apt install python3-gz-transport13 python3-gz-msgs10")
        self.create_subscription(Odometry, "odom", self.on_odom, 5)
        self.create_timer(0.05, self.tick)

    def on_odom(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.pose = (p.x, p.y, p.z, yaw)

    def tick(self):
        if self.pose is None:
            return
        now = time.monotonic()
        if now - self.last < 1.0 / (self.get_parameter("rate").value if HAVE_GZ else 4.0):
            return
        self.last = now
        x, y, z, yaw = self.pose
        d = self.get_parameter("dist").value
        h = self.get_parameter("height").value
        lh = self.get_parameter("look_height").value
        # smoothed camera position behind the robot
        tgt = (x - d * math.cos(yaw), y - d * math.sin(yaw), z + h)
        if self.cam is None:
            self.cam = list(tgt)
        a = 0.35
        self.cam = [c + a * (t - c) for c, t in zip(self.cam, tgt)]
        cx, cy, cz = self.cam
        dx, dy, dz = x - cx, y - cy, (z + lh) - cz
        cyaw = math.atan2(dy, dx)
        pitch = math.atan2(-dz, math.hypot(dx, dy))      # +pitch looks down
        cp, sp, cy_, sy_ = math.cos(pitch / 2), math.sin(pitch / 2), math.cos(cyaw / 2), math.sin(cyaw / 2)
        # q = Rz(yaw) * Ry(pitch)
        qw = cy_ * cp
        qx = -sy_ * sp
        qy = cy_ * sp
        qz = sy_ * cp
        if HAVE_GZ:
            req = GUICamera()
            req.pose.position.x, req.pose.position.y, req.pose.position.z = cx, cy, cz
            req.pose.orientation.x, req.pose.orientation.y, req.pose.orientation.z, req.pose.orientation.w = qx, qy, qz, qw
            self.gz.request("/gui/move_to/pose", req, GUICamera, Boolean, 200)
        elif shutil.which("gz") and (self.proc is None or self.proc.poll() is not None):
            r = (f"pose: {{position: {{x: {cx}, y: {cy}, z: {cz}}}, orientation: {{x: {qx}, y: {qy}, z: {qz}, w: {qw}}}}}")
            self.proc = subprocess.Popen(["gz", "service", "-s", "/gui/move_to/pose", "--reqtype", "gz.msgs.GUICamera",
                                          "--reptype", "gz.msgs.Boolean", "--timeout", "300", "--req", r],
                                         stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def main():
    rclpy.init()
    n = GuiFollow()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
