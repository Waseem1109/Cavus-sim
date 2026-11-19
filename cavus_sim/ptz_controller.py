#!/usr/bin/env python3
"""PTZ camera controller for the Ehle head.

Mechanics (from the STEP): ptz_roll_joint rotates the arm about the robot x axis, ptz_swivel_joint (+-90 deg) swivels
the head about the arm's z axis, the lens looks along the head +x axis.  Pointing direction in the robot frame is
    d = Rx(roll) * Rz(swivel) * x   =  (cos s, sin s cos r, sin s sin r)
so a requested (pan, tilt) is converted to (roll, swivel) here.

Topics (namespace = robot ns, e.g. /wheel):
  in : ptz/cmd            geometry_msgs/Vector3   x = pan [rad] (+left), y = tilt [rad] (+up), z = zoom [1..8]
  in : ptz/image_raw      sensor_msgs/Image       (bridged from gazebo)
  out: ptz/roll_cmd, ptz/swivel_cmd  std_msgs/Float64  (bridged to the gazebo joint position controllers)
  out: ptz/image_zoom     sensor_msgs/Image       digital zoom of image_raw (what you look at in RViz)
  out: ptz/state          geometry_msgs/Vector3   current commanded pan/tilt/zoom
Parameter sweep:=true (default): the arm rolls continuously in one direction (spin_rate rad/s, positive = clockwise seen
from behind the robot) with the lens ~32 deg off the forward axis, wide FOV, no zoom, until a ptz/cmd message arrives.
"""
import math

import numpy as np
import rclpy
from geometry_msgs.msg import Vector3
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Float64

SWIVEL_MAX = math.radians(90.0)


def dir_to_joints(pan, tilt, last_roll):
    d = np.array([math.cos(tilt) * math.cos(pan), math.cos(tilt) * math.sin(pan), math.sin(tilt)])
    s = math.acos(max(-1.0, min(1.0, d[0])))
    s = min(s, SWIVEL_MAX)
    if math.hypot(d[1], d[2]) < 1e-3:       # looking straight ahead: roll undefined -> keep
        return last_roll, s
    return math.atan2(d[2], d[1]), s


class PtzController(Node):
    def __init__(self):
        super().__init__("ptz_controller")
        self.declare_parameter("sweep", True)
        self.declare_parameter("max_rate", 1.6)         # rad/s joint slew rate
        self.declare_parameter("zoom_output", True)
        self.declare_parameter("spin_rate", 0.25)        # rad/s, + = clockwise seen from behind the robot (rotation about +x)
        self.declare_parameter("spin_swivel_deg", 32.0)  # mean angle of the lens from the forward axis while spinning
        self.sweep = self.get_parameter("sweep").value
        self.rate = self.get_parameter("max_rate").value
        self.pub_roll = self.create_publisher(Float64, "ptz/roll_cmd", 10)
        self.pub_sw = self.create_publisher(Float64, "ptz/swivel_cmd", 10)
        self.pub_state = self.create_publisher(Vector3, "ptz/state", 10)
        self.pub_zoom = self.create_publisher(Image, "ptz/image_zoom", 2)
        self.create_subscription(Vector3, "ptz/cmd", self.on_cmd, 10)
        self.create_subscription(Image, "ptz/image_raw", self.on_image, 2)
        self.target = (0.0, 0.0, 1.0)
        self.roll = 0.0
        self.swivel = 0.0
        self.zoom = 1.0
        self.t0 = self.get_clock().now()
        self.last = self.t0
        self.create_timer(0.02, self.step)

    def on_cmd(self, m):
        self.sweep = False
        self.target = (m.x, m.y, max(1.0, min(8.0, m.z if m.z > 0 else 1.0)))

    def step(self):
        now = self.get_clock().now()
        dt = (now - self.last).nanoseconds * 1e-9
        self.last = now
        if dt <= 0 or dt > 0.5:
            return
        t = (now - self.t0).nanoseconds * 1e-9
        if self.sweep:
            # continuous scan in ONE direction: the arm keeps rolling about the robot x axis at a slow, constant rate
            # while the swivel moves slowly between ~22 and ~42 deg, so the lens draws a spiral over the whole pipe wall
            self.roll += self.get_parameter("spin_rate").value * dt
            s_t = math.radians(self.get_parameter("spin_swivel_deg").value + 10.0 * math.sin(0.1 * t))
            s_t = min(s_t, SWIVEL_MAX)
            self.swivel += max(-0.5 * dt, min(0.5 * dt, s_t - self.swivel))
            self.zoom = 1.0
            self.target = (0.0, 0.0, 1.0)
            pan, tilt = 0.0, 0.0
        else:
            pan, tilt, zoom = self.target
            r_t, s_t = dir_to_joints(pan, tilt, self.roll)
            dr = (r_t - self.roll + math.pi) % (2 * math.pi) - math.pi      # manual command: shortest way round
            lim = self.rate * dt
            self.roll += max(-lim, min(lim, dr))
            self.swivel += max(-lim, min(lim, s_t - self.swivel))
            self.zoom += max(-2 * dt, min(2 * dt, zoom - self.zoom))
        self.pub_roll.publish(Float64(data=self.roll))
        self.pub_sw.publish(Float64(data=self.swivel))
        self.pub_state.publish(Vector3(x=pan, y=tilt, z=self.zoom))

    def on_image(self, m):
        if self.zoom < 1.02:
            self.pub_zoom.publish(m)
            return
        a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, -1)
        h, w = a.shape[:2]
        ch, cw = int(h / self.zoom), int(w / self.zoom)
        y0, x0 = (h - ch) // 2, (w - cw) // 2
        yi = (y0 + (np.arange(h) * ch) // h)
        xi = (x0 + (np.arange(w) * cw) // w)
        out = a[yi][:, xi]
        o = Image()
        o.header = m.header
        o.height, o.width, o.encoding, o.step = h, w, m.encoding, w * a.shape[2]
        o.is_bigendian = m.is_bigendian
        o.data = out.tobytes()
        self.pub_zoom.publish(o)


def main():
    rclpy.init()
    n = PtzController()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
