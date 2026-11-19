#!/usr/bin/env python3
"""Stitches the six cube-face cameras of the Insta360 model into one equirectangular 360 degree image.

  in : insta/{front,back,left,right,up,down}   sensor_msgs/Image  (rgb8, 90 deg FOV each; bridged from gazebo)
  out: insta360/equirect                       sensor_msgs/Image  (rgb8, width x width/2)
The camera poses are generated in tools/generate_models.py with exactly the rotations used below.
"""
import math

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image

FACES = {"front": (0, 0), "back": (0, math.pi), "left": (0, math.pi / 2), "right": (0, -math.pi / 2),
         "up": (-math.pi / 2, 0), "down": (math.pi / 2, 0)}          # (pitch, yaw)


def rot(pitch, yaw):
    cy, sy, cp, sp = math.cos(yaw), math.sin(yaw), math.cos(pitch), math.sin(pitch)
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    return Rz @ Ry


class Stitcher(Node):
    def __init__(self):
        super().__init__("insta360_stitcher")
        self.declare_parameter("width", 1024)
        self.declare_parameter("rate", 10.0)
        self.W = int(self.get_parameter("width").value)
        self.H = self.W // 2
        self.imgs = {}
        self.maps = None
        for k in FACES:
            self.create_subscription(Image, f"insta/{k}", lambda m, k=k: self.imgs.__setitem__(k, m), 2)
        self.pub = self.create_publisher(Image, "insta360/equirect", 2)
        self.create_timer(1.0 / self.get_parameter("rate").value, self.tick)

    def build(self, fw, fh):
        W, H = self.W, self.H
        lon = math.pi * (1.0 - 2.0 * (np.arange(W) + 0.5) / W)          # centre column = forward, left = +y
        lat = math.pi / 2 - math.pi * (np.arange(H) + 0.5) / H
        LON, LAT = np.meshgrid(lon, lat)
        d = np.stack([np.cos(LAT) * np.cos(LON), np.cos(LAT) * np.sin(LON), np.sin(LAT)], -1)      # robot frame x fwd, y left, z up
        self.maps = {}
        for k, (pitch, yaw) in FACES.items():
            dc = d @ rot(pitch, yaw)                    # = R^T d  (row-vector form)
            x, y, z = dc[..., 0], dc[..., 1], dc[..., 2]
            m = (x > 1e-6) & (x >= np.abs(y)) & (x >= np.abs(z))
            u = np.where(m, -y / np.where(x == 0, 1, x), 0)             # image right = -y_cam
            v = np.where(m, -z / np.where(x == 0, 1, x), 0)             # image down  = -z_cam
            px = np.clip(((u + 1) * 0.5 * fw).astype(int), 0, fw - 1)
            py = np.clip(((v + 1) * 0.5 * fh).astype(int), 0, fh - 1)
            self.maps[k] = (m, py[m], px[m])

    def tick(self):
        if len(self.imgs) < 6:
            return
        any_img = next(iter(self.imgs.values()))
        if self.maps is None:
            self.build(any_img.width, any_img.height)
        out = np.zeros((self.H, self.W, 3), np.uint8)
        for k, (m, py, px) in self.maps.items():
            im = self.imgs[k]
            a = np.frombuffer(im.data, np.uint8).reshape(im.height, im.width, -1)[..., :3]
            out[m] = a[py, px]
        o = Image()
        o.header = any_img.header
        o.header.frame_id = any_img.header.frame_id
        o.height, o.width, o.encoding, o.step = self.H, self.W, "rgb8", self.W * 3
        o.data = out.tobytes()
        self.pub.publish(o)


def main():
    rclpy.init()
    n = Stitcher()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
