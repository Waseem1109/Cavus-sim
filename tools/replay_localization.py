#!/usr/bin/env python3
"""Replays a recording of gz_record_sensors.py through cavus_sim.loc_core and compares with the ground truth.
usage: replay_localization.py <loc_x.npz> <wheel|screw> [--no-depth] [--noise-seed N]"""
import math, os, sys
import numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from cavus_sim.loc_core import PipeEKF, skid_odometry, screw_odometry, hydrostatic_pressure, depth_from_pressure, wrap

f, ns = sys.argv[1], sys.argv[2]
SCALE = float(sys.argv[sys.argv.index("--scale") + 1]) if "--scale" in sys.argv else 1.0      # odometer calibration factor
use_depth = ns == "screw" and "--no-depth" not in sys.argv
rng = np.random.default_rng(int(sys.argv[sys.argv.index("--noise-seed") + 1]) if "--noise-seed" in sys.argv else 1)
d = np.load(f)
imu, js, gt, names = d["imu"], d["js"], d["gt"], list(d["joints"])
def yaw_of(q): return math.atan2(2 * (q[3] * q[2] + q[0] * q[1]), 1 - 2 * (q[1] ** 2 + q[2] ** 2))
g0 = gt[0]; pose0 = (g0[1], g0[2], g0[3], yaw_of(g0[4:8]))
ekf = PipeEKF(pose0)
idx = {n.split("::")[-1]: i + 1 for i, n in enumerate(names)}
SURF, P_ATM_ERR = -0.1, 150.0          # sewage surface height; unknown atmospheric offset of the reference [Pa]
events = [(r[0], 0, r) for r in imu] + [(r[0], 1, r) for r in js]
if use_depth: events += [(t, 2, None) for t in np.arange(gt[0][0], gt[-1][0], 0.05)]
events.sort(key=lambda e: (e[0], e[1]))
gtt = gt[:, 0]
def truth(t):
    i = min(len(gt) - 1, int(np.searchsorted(gtt, t)))
    return gt[i]
prev = None; yaw_dr = pose0[3]; xdr = np.array([pose0[0], pose0[1]]); tdr = None; dist_odo = 0.0; atm_walk = 0.0
rows = []; last_row_t = -1
for t, kind, r in events:
    if kind == 0:
        if prev is not None: ekf.predict(r[1:4], r[4:7], t - prev)
        prev = t
    elif kind == 1:
        if ns == "wheel":
            wl = 0.5 * (r[idx["wheel_fl_joint"]] + r[idx["wheel_rl_joint"]]); wr = 0.5 * (r[idx["wheel_fr_joint"]] + r[idx["wheel_rr_joint"]])
            v, w = skid_odometry(wl, wr, 0.06204, 0.30)
        else:
            v, w = screw_odometry(r[idx["drum_left_joint"]], r[idx["drum_right_joint"]], 0.24, 0.078)
        v *= SCALE
        ekf.update_speed(v)
        if abs(v) < 0.003 and abs(w) < 0.01: ekf.update_still(imu[min(len(imu) - 1, int(np.searchsorted(imu[:, 0], t)))][3])
        if tdr is not None:                                            # pure wheel-odometry dead reckoning (baseline)
            dt = t - tdr; yaw_dr += w * dt; xdr += v * dt * np.array([math.cos(yaw_dr), math.sin(yaw_dr)]); dist_odo += abs(v) * dt
        tdr = t
    else:
        gtr = truth(t); atm_walk += rng.normal(0, 0.05)
        p = hydrostatic_pressure(gtr[3], SURF) + P_ATM_ERR + atm_walk + rng.normal(0, 20.0)
        ekf.update_z(SURF - depth_from_pressure(p, 101325.0), 0.015)
    if kind == 1 and t - last_row_t >= 1.0:
        gtr = truth(t); last_row_t = t
        rows.append((t - gt[0][0], gtr[1], gtr[2], gtr[3], yaw_of(gtr[4:8]), ekf.x[0], ekf.x[1], ekf.x[2], ekf.x[3], xdr[0], xdr[1], dist_odo, ekf.x[5]))
R = np.array(rows)
e_ekf = np.hypot(R[:, 5] - R[:, 1], R[:, 6] - R[:, 2]); e_dr = np.hypot(R[:, 9] - R[:, 1], R[:, 10] - R[:, 2])
ez = R[:, 7] - R[:, 3]; eyaw = np.degrees([wrap(a - b) for a, b in zip(R[:, 8], R[:, 4])])
dist_true = np.sum(np.hypot(np.diff(R[:, 1]), np.diff(R[:, 2])))
print(f"{ns}: {R[-1,0]:.0f} s, true path length {dist_true:.1f} m, wheel-odometer distance {R[-1,11]:.1f} m  ({100*(R[-1,11]/dist_true-1):+.0f} %)")
print(f"horizontal error  EKF: end {e_ekf[-1]:.2f} m  max {e_ekf.max():.2f} m   |  wheel-only dead reckoning: end {e_dr[-1]:.2f} m  max {e_dr.max():.2f} m")
print(f"z error  mean {ez.mean()*100:.1f} cm  max |{np.abs(ez).max()*100:.1f}| cm   yaw error end {eyaw[-1]:.1f} deg max |{np.abs(eyaw).max():.1f}| deg   gyro bias estimate {R[-1,12]*1000:.2f} mrad/s")
np.savetxt(f.replace(".npz", "_replay.csv"), R, delimiter=",", header="t,gx,gy,gz,gyaw,ex,ey,ez,eyaw,dx,dy,dist_odo,bias", fmt="%.4f")
