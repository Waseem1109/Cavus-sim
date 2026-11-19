#!/usr/bin/env python3
"""Checks that cavus_sim._fast (C++) gives the same results as the Python code and compares the speed.   usage: bench_fast.py"""
import math, os, sys, time
import numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from cavus_sim import _fast
from cavus_sim.loc_core import PipeEKF
FACES = [(0, 0), (0, math.pi), (0, math.pi / 2), (0, -math.pi / 2), (-math.pi / 2, 0), (math.pi / 2, 0)]

def rot(pitch, yaw):
    cy, sy, cp, sp = math.cos(yaw), math.sin(yaw), math.cos(pitch), math.sin(pitch)
    return np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]]) @ np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])

def np_build(W, fw, fh):                      # copy of insta360_stitcher.Stitcher.build
    H = W // 2
    lon = math.pi * (1.0 - 2.0 * (np.arange(W) + 0.5) / W); lat = math.pi / 2 - math.pi * (np.arange(H) + 0.5) / H
    LON, LAT = np.meshgrid(lon, lat)
    d = np.stack([np.cos(LAT) * np.cos(LON), np.cos(LAT) * np.sin(LON), np.sin(LAT)], -1); maps = []
    for pitch, yaw in FACES:
        dc = d @ rot(pitch, yaw); x, y, z = dc[..., 0], dc[..., 1], dc[..., 2]
        m = (x > 1e-6) & (x >= np.abs(y)) & (x >= np.abs(z)); u = np.where(m, -y / np.where(x == 0, 1, x), 0); v = np.where(m, -z / np.where(x == 0, 1, x), 0)
        maps.append((m, np.clip(((v + 1) * 0.5 * fh).astype(int), 0, fh - 1)[m], np.clip(((u + 1) * 0.5 * fw).astype(int), 0, fw - 1)[m]))
    return maps

def best(f, n):
    t = time.perf_counter(); [f() for _ in range(n)]; return (time.perf_counter() - t) / n * 1000

print("== 360 stitching (6 faces -> equirect)")
for W, F in [(1024, 256), (2048, 1024), (4096, 1024)]:
    faces = [np.random.randint(0, 255, (F, F, 3), np.uint8) for _ in range(6)]
    tb_np = best(lambda: np_build(W, F, F), 1); tb_c = best(lambda: _fast.build_lut(W, F, F), 1)
    maps = np_build(W, F, F); lut = _fast.build_lut(W, F, F)
    def run_np():
        out = np.zeros((W // 2, W, 3), np.uint8)
        for (m, py, px), im in zip(maps, faces): out[m] = im[py, px]
        return out
    a, b = run_np(), _fast.remap(lut, faces)
    print(f"W={W} face={F}: identical={np.array_equal(a, b)}  lookup-table build numpy {tb_np:.0f} ms / C++ {tb_c:.0f} ms,  per frame numpy {best(run_np, 5):.1f} ms / C++ {best(lambda: _fast.remap(lut, faces), 5):.1f} ms")

print("== EKF predict (200 Hz IMU)")
g, a = (0.001, 0.0005, 0.002), (0.1, 0.0, 9.8)
e1, e2 = PipeEKF((1, 2, 0, 0.3)), _fast.PipeEKF((1, 2, 0, 0.3))
for i in range(2000):
    for e in (e1, e2):
        e.predict(g, a, 0.005)
        if i % 10 == 0: e.update_speed(0.1); e.update_z(0.01)
print("state difference python vs C++:", np.abs(np.array(e1.x) - np.array(e2.x)).max())
print(f"per predict python {best(lambda: e1.predict(g, a, 0.005), 20000) * 1000:.1f} us / C++ {best(lambda: e2.predict(g, a, 0.005), 20000) * 1000:.2f} us")
