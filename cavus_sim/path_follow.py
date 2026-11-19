"""Pipe centre-line lookup shared by auto_drive and screw_drive (numpy only).

The JSON written by tools/make_realistic_world.py has arrays s, x, y, z, yaw, pitch (one sample every 5 cm along the pipe axis)."""
import json
import math

import numpy as np


class Path:
    def __init__(self, d):
        self.s = np.asarray(d["s"], float)
        self.x = np.asarray(d["x"], float)
        self.y = np.asarray(d["y"], float)
        self.z = np.asarray(d["z"], float)
        self.yaw = np.asarray(d["yaw"], float)
        self.s_min = float(d.get("s_min", self.s[0]))
        self.s_max = float(d.get("s_max", self.s[-1]))
        self.hint = 0
        ds = np.gradient(self.s)
        self.kappa = np.gradient(np.unwrap(self.yaw)) / ds          # path curvature [1/m] (+ = turning left)

    @classmethod
    def load(cls, fn):
        return cls(json.load(open(fn)))

    def project(self, x, y):
        """-> (s, lateral error [m, + = robot is left of the axis], path heading [rad])"""
        n = len(self.s)
        lo, hi = max(0, self.hint - 80), min(n, self.hint + 80)
        i = lo + int(np.argmin((self.x[lo:hi] - x) ** 2 + (self.y[lo:hi] - y) ** 2))
        self.hint = i
        yaw = float(self.yaw[i])
        e = -math.sin(yaw) * (x - self.x[i]) + math.cos(yaw) * (y - self.y[i])
        return float(self.s[i]), e, yaw

    def curvature(self):
        return float(self.kappa[self.hint])


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def steer(path, x, y, yaw, v_sign, k_head=1.8, k_cross=2.5, max_w=0.6, max_head=0.35, v=0.0):
    """angular.z command for a robot at (x, y, yaw) moving forward (v_sign>0) or backward along the pipe axis, Stanley style."""
    s, e, py = path.project(x, y)
    des = -k_cross * e * (1.0 if v_sign >= 0 else -1.0)
    des = max(-max_head, min(max_head, des))
    err = wrap(yaw - py - des)
    ff = v * path.curvature()                                  # feed-forward: yaw rate needed to follow the curve at speed v (signed)
    return max(-max_w, min(max_w, -k_head * err + ff)), s, e, py
