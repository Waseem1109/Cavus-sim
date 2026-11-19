#!/usr/bin/env python3
"""Compose the design sheet PNG from the rendered views (render_suspension.py output dir). usage: make_design_sheet.py <dir>"""
import sys, os
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.image as mi
D = sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.environ.get("RENDER_DIR", "render"), "out")
img = lambda n: mi.imread(os.path.join(D, n + ".png"))
def crop(a, pad=12):
    import numpy as np
    m = (np.abs(a[..., :3] - a[0, 0, :3]).sum(-1) > 0.04)
    ys, xs = np.where(m); return a[max(ys.min()-pad,0):ys.max()+pad, max(xs.min()-pad,0):xs.max()+pad]
BG = "#f4f5f7"; TEAL = "#0d99a8"
fig = plt.figure(figsize=(20, 12.4), facecolor=BG)
fig.text(0.025, 0.965, "Cavus wheel module with swing-arm suspension", fontsize=26, weight="bold", color="#14181f")
fig.text(0.025, 0.93, "Concept for the wheel version, built from the Cavus STEP assembly. Wheelbase 241 mm, track 214 mm and width 250 mm unchanged.   Teal = new swing arms,  yellow = polyurethane torsion bushings.", fontsize=12.5, color="#444")
def put(rect, name, title):
    ax = fig.add_axes(rect); ax.imshow(crop(img(name))); ax.axis("off"); ax.set_title(title, loc="left", fontsize=14, weight="bold", color="#14181f"); return ax
put([0.02, 0.47, 0.45, 0.40], "iso", "Wheel module, front-left view")
ax = put([0.50, 0.55, 0.30, 0.36], "side_neutral", "Side view, right-hand wheels hidden: loaded ride position")
# numbered markers on side view (axes pixel coords of cropped image are unknown -> use axes fraction)
for n, (x, y) in {1: (0.06, 0.40), 2: (0.30, 0.30), 3: (0.50, 0.30), 4: (0.50, 0.62), 5: (0.88, 0.40)}.items():
    ax.text(x, y, str(n), transform=ax.transAxes, ha="center", va="center", fontsize=13, weight="bold", color="white",
            bbox=dict(boxstyle="circle,pad=0.25", fc="#c0392b", ec="white"))
leg = ["1  Offset belt stage: drive line moves inboard (y 78 -> 20 mm), clears rear spindle",
       "2  Swing arm with HTD 3M belt (rear arm trails, front arm leads)",
       "3  PU torsion bushing = spring and damper, sealed, no oil shock",
       "4  Central drive housing (2 mitre gears per side)",
       "5  Spindle into the wheel hub: wheel stays at its original position"]
fig.text(0.805, 0.88, "Legend", fontsize=13, weight="bold")
for i, t in enumerate(leg):
    fig.text(0.805, 0.84 - i * 0.055, t, fontsize=10.5, va="top", wrap=True, color="#222")
import textwrap
for t in list(fig.texts)[-5:]: t.set_text("\n".join(textwrap.wrap(t.get_text(), 42, subsequent_indent="    ")))
put([0.02, 0.06, 0.39, 0.36], "side_bump", "Full bump: arms +0.26 rad, wheels about 23 mm up")
put([0.43, 0.06, 0.12, 0.38], "bottom", "Underside")
def box(rect):
    a = fig.add_axes(rect); a.axis("off"); a.add_patch(plt.Rectangle((0, 0), 1, 1, fc="white", ec="#d8dbe0", transform=a.transAxes)); return a
a = box([0.565, 0.05, 0.205, 0.40])
rows = [("Arm length (pivot to axle)", "90.5 mm"), ("Pivot x, front / rear", "+30 / -30 mm"), ("Wheel spring rate", "4000 N/m"), ("Torsion rate", "32.8 N m/rad"),
        ("Damping ratio", "0.8"), ("Bump / droop stop", "+0.28 / -0.16 rad"), ("Static sag front / rear", "8 / 11 mm"), ("Added mass (estimate)", "about 0.5 kg")]
a.text(0.05, 0.94, "Suspension data", fontsize=12.5, weight="bold", transform=a.transAxes)
for i, (k, v) in enumerate(rows):
    y = 0.84 - i * 0.065; a.text(0.05, y, k, fontsize=10.5, transform=a.transAxes); a.text(0.95, y, v, fontsize=10.5, ha="right", family="monospace", transform=a.transAxes)
a.text(0.05, 0.30, "Removed: 4 gearboxes, 170 mm prop tube\nAdded: 2 housings, 2 offset belt stages,\n4 arms, 4 belts, 4 bushings\n\nNot designed yet: seals, bearings,\nbelt sizing, bump-stop details", fontsize=10, va="top", transform=a.transAxes, color="#333")
b = box([0.78, 0.05, 0.205, 0.40])
b.text(0.05, 0.94, "Gazebo test (gz-sim 8.10)", fontsize=12.5, weight="bold", transform=b.transAxes)
b.text(0.05, 0.885, "26 mm ridge in DN400, 0.15 m/s, heading hold", fontsize=9.5, color="#555", transform=b.transAxes)
b.text(0.68, 0.82, "rigid", fontsize=10.5, ha="right", weight="bold", transform=b.transAxes); b.text(0.94, 0.82, "sprung", fontsize=10.5, ha="right", weight="bold", transform=b.transAxes)
data = [("Full-width ridge", None), ("peak roll (deg)", (4.6, 1.5)), ("peak pitch (deg)", (6.2, 5.7)), ("body rise (mm)", (13.5, 14.2)),
        ("One-sided ridge", None), ("peak roll (deg)", (8.6, 4.0)), ("peak pitch (deg)", (6.2, 3.0)), ("body rise (mm)", (13.4, 7.3))]
for i, (k, v) in enumerate(data):
    y = 0.76 - i * 0.07
    if v is None: b.text(0.05, y, k, fontsize=10.5, weight="bold", transform=b.transAxes)
    else:
        b.text(0.08, y, k, fontsize=10, transform=b.transAxes); b.text(0.68, y, f"{v[0]}", fontsize=10, ha="right", transform=b.transAxes)
        b.text(0.94, y, f"{v[1]}", fontsize=10, ha="right", color=TEAL, weight="bold", transform=b.transAxes)
b.text(0.05, 0.17, "Sprung roughly halves roll and body rise on\none-sided obstacles. On a full-width step it\nis only neutral.", fontsize=9.5, va="top", transform=b.transAxes, color="#333")
fig.savefig(os.path.join(D, "Cavus_wheel_suspension_design.png"), dpi=110, facecolor=BG)
print("ok")
