#!/usr/bin/env python3
"""Plots the csv written by loc_eval (param csv:=...): ideal vs estimated x, y, z and the top view.
usage: plot_loc_csv.py <loc.csv> [out.png]"""
import sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

d = np.genfromtxt(sys.argv[1], delimiter=",", names=True)
t = d["t"] - d["t"][0]
fig, ax = plt.subplots(2, 3, figsize=(15, 8))
for i, c in enumerate("xyz"):
    a = ax[0, i]
    a.plot(t, d["t" + c], "g", label="ideal (ground truth)"); a.plot(t, d["e" + c], "r--", label="estimated")
    a.set_title(c + " [m]"); a.set_xlabel("t [s]"); a.grid(alpha=.3); a.legend()
a = ax[1, 0]
a.plot(d["tx"], d["ty"], "g", label="ideal"); a.plot(d["ex"], d["ey"], "r--", label="estimated"); a.set_aspect("equal", adjustable="datalim"); a.set_title("top view x-y [m]"); a.grid(alpha=.3); a.legend()
a = ax[1, 1]
a.plot(t, np.hypot(d["ex"] - d["tx"], d["ey"] - d["ty"]), label="horizontal"); a.plot(t, d["ez"] - d["tz"], label="z"); a.set_title("error [m]"); a.set_xlabel("t [s]"); a.grid(alpha=.3); a.legend()
a = ax[1, 2]
a.plot(t, np.degrees(np.unwrap(d["tyaw"])), "g"); a.plot(t, np.degrees(np.unwrap(d["eyaw"])), "r--"); a.set_title("yaw [deg]"); a.set_xlabel("t [s]"); a.grid(alpha=.3)
plt.tight_layout(); out = sys.argv[2] if len(sys.argv) > 2 else sys.argv[1].replace(".csv", ".png"); plt.savefig(out, dpi=110); print(out)
