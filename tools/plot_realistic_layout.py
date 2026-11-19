#!/usr/bin/env python3
"""Plan view + longitudinal profile of the realistic route. usage: plot_realistic_layout.py <out.png> [wheel|screw]"""
import json, os, sys
import numpy as np
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
PKG = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
out = sys.argv[1]; var = sys.argv[2] if len(sys.argv) > 2 else "wheel"
d = json.load(open(os.path.join(PKG, "worlds", "paths", f"realistic_{var}.json")))
s, x, y, z = (np.array(d[k]) for k in ("s", "x", "y", "z")); R = d["R"]; F = d["features"]; ch = d["chambers"]
fig, (a1, a2) = plt.subplots(2, 1, figsize=(15, 9), gridspec_kw=dict(height_ratios=[1.0, 1.0]), facecolor="#f4f5f7")
a1.set_facecolor("#f4f5f7"); a2.set_facecolor("#f4f5f7")
a1.plot(x, y, color="#8a5a2b", lw=6, solid_capstyle="round", alpha=.9)
for c in ch:
    i = int(np.argmin(abs(s - c))); a1.add_patch(plt.Circle((x[i], y[i]), 0.8 if var == "screw" else 0.62, fc="#555", ec="k", zorder=3))
    a1.text(x[i], y[i] + 1.2, f"MH s={c:.0f}", ha="center", fontsize=9)
def at(sv): i = int(np.argmin(abs(s - sv))); return x[i], y[i]
marks = {"offset joint": F["offset_up"], "sediment": F["mounds"][0], "roots": F["roots"], "lateral stub": F["lateral"], "sediment": F["mounds"][1],
         "rubble": F["rubble"], "displaced joint": F["offset_side"], "open joint": F["open_joint"]}
marks = [("offset joint", F["offset_up"]), ("sediment", F["mounds"][0]), ("roots", F["roots"]), ("lateral stub", F["lateral"]), ("sediment", F["mounds"][1]),
         ("rubble", F["rubble"]), ("displaced joint", F["offset_side"]), ("open joint", F["open_joint"])]
for k_, (n, sv) in enumerate(marks):
    px, py = at(sv); dy = -1.7 - 1.0 * (k_ % 2); a1.plot(px, py, "o", color="#c0392b", zorder=5)
    a1.annotate(n, (px, py), (px + (0.9 if k_ % 2 else -0.9), py + dy), ha="center", fontsize=8, color="#c0392b", arrowprops=dict(arrowstyle="-", color="#c0392b", lw=.6))
a1.text(at(22.7)[0], at(22.7)[1] + 1.1, "25 deg curve R8", fontsize=8, ha="center"); a1.text(at(35)[0] - 1.8, at(35)[1] + 1.4, "40 deg manhole bend", fontsize=8, ha="center")
a1.text(at(39)[0], at(39)[1] + 1.2, "S-curve R7", fontsize=8, ha="center")
a1.set_aspect("equal"); a1.set_ylim(min(y) - 4.2, max(y) + 2.6); a1.set_title(f"Plan view  ({var} variant, DN{int(R * 2000)}, route {s[-1] - s[0]:.0f} m)", loc="left", fontsize=13, weight="bold"); a1.set_xlabel("x [m]"); a1.set_ylabel("y [m]"); a1.grid(alpha=.25)
a2.fill_between(s, z - R, z - R - 0.3, color="#b8a58a", alpha=.7, label="ground")
a2.plot(s, z - R, color="#5a3a1a", lw=2, label="invert"); a2.plot(s, z + R, color="#5a3a1a", lw=2, label="crown")
if var == "screw": a2.axhline(-0.1, color="#3b7dd8", lw=1.5, label="sewage level (flat)")
else: a2.plot(s, z - R + 0.012, color="#3b7dd8", lw=1.2, label="trickle")
for c in ch: a2.axvline(c, color="#555", lw=6, alpha=.25)
a2.set_title(f"Longitudinal profile (vertical x1; max slope {d['max_slope_deg']:.1f} deg)", loc="left", fontsize=13, weight="bold"); a2.set_xlabel("route [m]"); a2.set_ylabel("height [m]"); a2.grid(alpha=.25); a2.legend(loc="upper right", fontsize=8)
a2.set_aspect(8)
fig.tight_layout(); fig.savefig(out, dpi=110, facecolor="#f4f5f7"); print("ok")
