#!/usr/bin/env python3
"""Converts the simulated lidar cloud into the Velodyne-style layout FAST-LIO2 expects (fields x y z intensity ring time).
  in : lidar/points (PointCloud2 from gazebo)     out: lidar/points_fastlio (PointCloud2)
Non-finite points (no return) are dropped; ring = vertical layer from the elevation angle; time = per-point offset [s].
The simulated lidar takes a snapshot, so the offset is made tiny (scan_time 1e-4 s): FAST-LIO2 then does no (wrong) de-skewing."""
import math

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2, PointField

DT = np.dtype([("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("intensity", "<f4"), ("ring", "<u2"), ("time", "<f4")])


class LidarAdapter(Node):
    def __init__(self):
        super().__init__("lidar_adapter")
        P = self.declare_parameter
        P("layers", 32); P("elev_min", -0.1222); P("elev_max", 0.9076); P("scan_time", 1e-4); P("min_range", 0.1)
        self.pub = self.create_publisher(PointCloud2, "lidar/points_fastlio", 5)
        self.create_subscription(PointCloud2, "lidar/points", self.cb, 5)

    def cb(self, m):
        n = m.width * m.height
        if n == 0:
            return
        f = {p.name: p.offset for p in m.fields}
        raw = np.frombuffer(bytes(m.data), dtype=np.uint8).reshape(n, m.point_step)
        xyz = np.stack([raw[:, f[a]:f[a] + 4].copy().view("<f4").ravel() for a in "xyz"], 1)
        inten = raw[:, f["intensity"]:f["intensity"] + 4].copy().view("<f4").ravel() if "intensity" in f else np.zeros(n, "<f4")
        ok = np.isfinite(xyz).all(1)
        r = np.linalg.norm(xyz, axis=1)
        ok &= r > self.get_parameter("min_range").value
        xyz, inten, r = xyz[ok], inten[ok], r[ok]
        lo, hi, L = (self.get_parameter(k).value for k in ("elev_min", "elev_max", "layers"))
        ring = np.clip(np.round((np.arcsin(np.clip(xyz[:, 2] / r, -1, 1)) - lo) / (hi - lo) * (L - 1)), 0, L - 1)
        az = np.arctan2(xyz[:, 1], xyz[:, 0])
        out = np.empty(len(xyz), DT)
        out["x"], out["y"], out["z"], out["intensity"], out["ring"] = xyz[:, 0], xyz[:, 1], xyz[:, 2], inten, ring
        out["time"] = (az + math.pi) / (2 * math.pi) * self.get_parameter("scan_time").value + 1e-7
        o = PointCloud2()
        o.header = m.header
        o.height, o.width, o.is_bigendian, o.is_dense = 1, len(out), False, True
        o.fields = [PointField(name=n, offset=DT.fields[n][1], datatype=t, count=1) for n, t in
                    (("x", 7), ("y", 7), ("z", 7), ("intensity", 7), ("ring", 4), ("time", 7))]
        o.point_step, o.row_step = DT.itemsize, DT.itemsize * len(out)
        o.data = out.tobytes()
        self.pub.publish(o)


def main():
    rclpy.init()
    n = LidarAdapter()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    rclpy.try_shutdown()
