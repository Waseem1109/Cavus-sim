#!/usr/bin/env python3
"""Writes the event file for cavus_loc_cpp/test/replay_test.cpp from a gz_record_sensors.py recording, plus the Python EKF result for comparison.
usage: export_replay_csv.py <loc_x.npz> <wheel|screw> <out_events.csv> [--scale S]"""
import math, os, sys
R = lambda x: format(float(x), ".17g")
import numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from cavus_sim.loc_core import PipeEKF, skid_odometry, screw_odometry, hydrostatic_pressure, depth_from_pressure, wrap
f, ns, out = sys.argv[1], sys.argv[2], sys.argv[3]
SCALE = float(sys.argv[sys.argv.index("--scale") + 1]) if "--scale" in sys.argv else 1.0
use_depth = ns == "screw"
rng = np.random.default_rng(1)
d = np.load(f); imu, js, gt, names = d["imu"], d["js"], d["gt"], list(d["joints"])
yaw_of = lambda q: math.atan2(2 * (q[3] * q[2] + q[0] * q[1]), 1 - 2 * (q[1] ** 2 + q[2] ** 2))
g0 = gt[0]; pose0 = (g0[1], g0[2], g0[3], yaw_of(g0[4:8])); ekf = PipeEKF(pose0)
idx = {n.split("::")[-1]: i + 1 for i, n in enumerate(names)}
events = [(r[0], 0, r) for r in imu] + [(r[0], 1, r) for r in js]
if use_depth: events += [(t, 2, None) for t in np.arange(gt[0][0], gt[-1][0], 0.05)]
events.sort(key=lambda e: (e[0], e[1])); gtt = gt[:, 0]
truth = lambda t: gt[min(len(gt) - 1, int(np.searchsorted(gtt, t)))]
L = ["P," + ",".join(R(a) for a in pose0)]; prev = None; last = -1; walk = 0.0
for t, kind, r in events:
    if kind == 0:
        if prev is not None: ekf.predict(r[1:4], r[4:7], t - prev)
        prev = t; L.append("I," + ",".join(R(x) for x in r))
    elif kind == 1:
        if ns == "wheel":
            v, w = skid_odometry(0.5 * (r[idx["wheel_fl_joint"]] + r[idx["wheel_rl_joint"]]), 0.5 * (r[idx["wheel_fr_joint"]] + r[idx["wheel_rr_joint"]]), 0.06204, 0.30)
        else:
            v, w = screw_odometry(r[idx["drum_left_joint"]], r[idx["drum_right_joint"]], 0.24, 0.078)
        v *= SCALE; ekf.update_speed(v); gz = imu[min(len(imu) - 1, int(np.searchsorted(imu[:, 0], t)))][3]
        if abs(v) < 0.003 and abs(w) < 0.01: ekf.update_still(gz)
        L.append(f"S,{R(t)},{R(v)},{R(w)},{R(gz)}")
        if t - last >= 1.0:
            last = t; g = truth(t); L.append(f"T,{R(t)},{R(g[1])},{R(g[2])},{R(g[3])},{R(yaw_of(g[4:8]))}")
    else:
        g = truth(t); walk += rng.normal(0, 0.05)
        p = hydrostatic_pressure(g[3], -0.1) + 150.0 + walk + rng.normal(0, 20.0)
        z = -0.1 - depth_from_pressure(p, 101325.0); ekf.update_z(z, 0.015); L.append(f"Z,{R(t)},{R(z)}")
open(out, "w").write("\n".join(L) + "\n")
print("python final state x %.4f y %.4f z %.4f yaw %.4f v %.4f b %.6f" % tuple(ekf.x))
