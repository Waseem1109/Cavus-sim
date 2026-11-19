#!/usr/bin/env python3
"""Suspended wheel module: build the meshes (base_susp.dae + 4 swing arms) from the original STEP shells.

Needs wheel.pkl (written by shells.py from Cavus_assembly_wheel.STEP; path in the environment variable WHEEL_PKL, default ./wheel.pkl), cadquery-free at run time of the sim.
Writes: models/cavus_wheel/meshes/{base_susp,arm_fl,arm_fr,arm_rl,arm_rr}.dae and tools/wheel_susp.json

Concept (see README "Suspended wheel module"):
  * the 4 original gearboxes + the 170 mm prop tube are removed
  * ONE central drive housing per side, at the middle of the wheelbase, takes the existing D8 drive tube from the bulkhead coupling
  * two swing arms per side pivot on the central housing (rear arm trails, front arm leads), 90.5 mm long, carrying an HTD 3M belt
    to a D20 spindle that goes through the arm end into the wheel hub -> the wheels stay exactly where they are
    (wheelbase 241 mm, track 214 mm, width 250 mm unchanged)
  * a polyurethane torsion bushing on each pivot is the spring AND (hysteresis) the damper, sealed, no oil shock
"""
import json, os, pickle, sys
import numpy as np
import trimesh

sys.path.insert(0, os.path.dirname(__file__))
from make_assets import write_dae, merge, to_ros, bb, ALU, DARK, ORANGE, EHLE      # noqa: E402

PKG = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
PKL = os.environ.get("WHEEL_PKL", "wheel.pkl")

TEAL = (0.05, 0.60, 0.66)      # swing arms (new part, easy to see)
PU = (0.96, 0.78, 0.10)        # polyurethane torsion bushing
STEEL = (0.62, 0.64, 0.68)

XP = 0.030                     # pivot x (+front / -rear) from the base origin
X_WHEEL = 0.1205               # wheel axle x (unchanged)
LA = X_WHEEL - XP              # arm length 0.0905
Y_ARM = 0.048                  # arm band centre (inboard of the wheel, outboard of the drive housing), |y|
Y_HUB = 0.107                  # wheel centre |y| (unchanged)
Y_SPINDLE_END = 0.124
ARM_H = 0.044                  # arm case height (z)  (low profile: clears the sole plate at full bump)
ARM_T = 0.028                  # arm case thickness (y)


def box(c, e):
    m = trimesh.creation.box(extents=e); m.apply_translation(c); return m


def cyl_y(c, r, length, sections=40):
    m = trimesh.creation.cylinder(radius=r, height=length, sections=sections)
    m.apply_transform(trimesh.transformations.rotation_matrix(np.pi / 2, [1, 0, 0]))      # z axis -> y axis
    m.apply_translation(c); return m


def cyl_x(c, r, length, sections=32):
    m = trimesh.creation.cylinder(radius=r, height=length, sections=sections)
    m.apply_transform(trimesh.transformations.rotation_matrix(np.pi / 2, [0, 1, 0]))      # z axis -> x axis
    m.apply_translation(c); return m


def cat(ms):
    V, F, off = [], [], 0
    for m in ms:
        V.append(np.asarray(m.vertices)); F.append(np.asarray(m.faces) + off); off += len(m.vertices)
    return np.vstack(V), np.vstack(F)


def arm_meshes(side, fb):
    """Arm in its own frame (origin = pivot centre, x forward, y left, z up). side = +1 left / -1 right, fb = +1 front / -1 rear."""
    s, d = side, fb
    yc = s * Y_ARM
    case = box((d * (LA / 2), yc, 0), (LA + 0.052, ARM_T, ARM_H))
    pivot_boss = cyl_y((0, yc, 0), 0.022, ARM_T + 0.004)
    end_boss = cyl_y((d * LA, yc, 0), 0.022, ARM_T + 0.004)
    spindle_len = Y_SPINDLE_END - (Y_ARM - 0.016)
    spindle = cyl_y((d * LA, s * ((Y_ARM - 0.016) + spindle_len / 2), 0), 0.010, spindle_len, 24)
    bushing = cyl_y((0, s * (Y_ARM + ARM_T / 2 + 0.004), 0), 0.019, 0.008)                  # PU torsion bushing on the pivot, outboard face of the arm
    pivot_pin = cyl_y((0, s * (Y_ARM + ARM_T / 2 + 0.010), 0), 0.008, 0.006)
    return [("arm", TEAL, *cat([case, pivot_boss, end_boss])),
            ("steel", STEEL, *cat([spindle, pivot_pin])),
            ("pu", PU, *cat([bushing]))]


def static_parts():
    """Fixed parts added to the base (lists of trimesh meshes): (dark, alu). Per side:
       central drive housing (2 mitre gears, 2 lateral output shafts), drive tube routed INBOARD (y = 0.020) so it does not cross the rear wheel
       spindles, and a small 1:1 offset belt stage next to the bulkhead coupling that moves the drive line from y = 0.078 to y = 0.020."""
    dark, alu = [], []
    for s in (+1, -1):
        dark.append(box((0, s * 0.019, 0), (0.118, 0.026, 0.064)))                          # central housing
        dark.append(box((-0.146, s * 0.050, 0), (0.020, 0.084, 0.036)))                     # offset belt stage (y 0.078 -> 0.020)
        alu.append(cyl_x((-0.097, s * 0.020, 0), 0.009, 0.078))                             # drive tube, inboard
        for xp in (-XP, XP):
            alu.append(cyl_y((xp, s * 0.033, 0), 0.014, 0.004))                             # pivot shaft collar on the housing face
    return dark, alu


def main():
    it = pickle.load(open(PKL, "rb"))
    L = json.load(open(os.path.join(PKG, "tools", "wheel_layout.json")))
    O = np.array(L["O_sw"])
    c1 = [x for x in it if x["comp"] == 1]
    eh = [x for x in it if x["comp"] == 2]

    def ros_box(x):
        b = np.array(x["bbox"], float); a = (b[:3] - O) / 1000; c = (b[3:] - O) / 1000
        P = np.array([[a[0], -a[2], a[1]], [c[0], -c[2], c[1]]]); return P.min(0), P.max(0)

    tyres = [x for x in c1 if abs(x["area"] - 35379) < 5]
    used = set()
    for t in tyres:
        lo, hi = bb(t)[:3] - 2, bb(t)[3:] + 2
        for y in c1:
            if np.all(bb(y)[:3] >= lo) and np.all(bb(y)[3:] <= hi): used.add(y["idx"])

    removed = []
    for x in c1:
        if x["idx"] in used: continue
        lo, hi = ros_box(x)
        ylo, yhi = (lo[1], hi[1]) if lo[1] > 0 else (-hi[1], -lo[1])
        gearbox = ylo >= 0.040 and yhi <= 0.126 and lo[2] >= -0.066 and hi[2] <= 0.052 and (
            (lo[0] >= -0.159 and hi[0] <= -0.082) or (lo[0] >= 0.082 and hi[0] <= 0.153))
        tube = lo[0] >= -0.087 and hi[0] <= 0.087 and ylo >= 0.064 and yhi <= 0.092 and abs(lo[2]) <= 0.013 and abs(hi[2]) <= 0.013
        if gearbox or tube:
            removed.append(x)
    rem_idx = {x["idx"] for x in removed}
    print("removed shells:", len(removed), "area", round(sum(x["area"] for x in removed)), "ids", sorted(rem_idx)[:60])

    def base_col(x):
        a = x["area"]
        if abs(a - 154291) < 5: return DARK
        if abs(a - 26672) < 20 or abs(a - 6699) < 20: return (0.18, 0.19, 0.21)
        if abs(a - 16384) < 20: return (0.12, 0.12, 0.13)
        return ALU

    base_items = [x for x in c1 if x["idx"] not in used and x["idx"] not in rem_idx]
    groups = merge(base_items, base_col, O, (0, 0, 0))
    est = [x for x in eh if x["idx"] <= 24]
    by = {}
    for x in est: by.setdefault(EHLE.get(x["idx"], ALU), []).append(x)
    for c, xs in by.items():
        Vs, Fs, off = [], [], 0
        for x in xs: Vs.append(to_ros(x["V"], O, (0, 0, 0))); Fs.append(x["F"] + off); off += len(x["V"])
        groups.append((f"ehle{len(groups)}", c, np.vstack(Vs), np.vstack(Fs)))

    # new static parts on the base
    new_dark, new_alu = static_parts()
    groups.append(("susp_housing", (0.14, 0.15, 0.17), *cat(new_dark)))
    groups.append(("susp_alu", ALU, *cat(new_alu)))
    mdir = os.path.join(PKG, "models", "cavus_wheel", "meshes")
    write_dae(os.path.join(mdir, "base_susp.dae"), groups)

    # arms (frame: origin at the pivot, parallel to the base frame)
    arms = {}
    for s, sn in ((+1, "l"), (-1, "r")):
        for fb, fn in ((+1, "f"), (-1, "r")):
            write_dae(os.path.join(mdir, f"arm_{fn}{sn}.dae"), arm_meshes(s, fb))
            arms[f"arm_{fn}{sn}"] = dict(origin=[fb * XP, 0.0, 0.0], wheel=f"wheel_{fn}{sn}",
                                         wheel_rel=[fb * LA, s * Y_HUB, 0.0])
    out = dict(xp=XP, la=LA, y_arm=Y_ARM, arm_h=ARM_H, arm_t=ARM_T, arms=arms, removed=len(removed))
    json.dump(out, open(os.path.join(PKG, "tools", "wheel_susp.json"), "w"), indent=1)
    print("wrote base_susp.dae + 4 arm meshes; arm length", round(LA, 4))


if __name__ == "__main__":
    main()
