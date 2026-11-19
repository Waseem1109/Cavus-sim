#!/usr/bin/env python3
"""Cut the two SolidWorks assemblies (Cavus_assembly_wheel.STEP / Cavus_assembly_Screw.STEP) into per-link
COLLADA meshes + a JSON description used by generate_models.py.

Needs: cadquery's OCP, numpy, trimesh.  NOT needed at run time - the generated files are in the package.

Frames
  SolidWorks file : X forward, Y up, Z right (mm)
  ROS / Gazebo    : x forward, y left, z up (m)   p_ros = (x, -z, y)
"""
import sys, json, pickle, os
import numpy as np
import trimesh

PKG = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))

# ---------- colours (the STEP files carry none) ----------
ALU, DARK, BLACK, ORANGE = (0.72, 0.74, 0.77), (0.16, 0.17, 0.19), (0.07, 0.07, 0.08), (0.93, 0.48, 0.10)
EHLE = {  # index of the Ehle part -> colour (same list as the Ehle model)
    **{i: (0.72, 0.73, 0.75) for i in (0, 1, 2, 3, 4, 22, 23, 24, 30, 32, 34, 47)},
    5: (0.12, 0.12, 0.12), 6: BLACK, 19: BLACK, 21: BLACK, 36: BLACK,
    **{i: (0.85, 0.65, 0.20) for i in range(7, 19)},
    20: (0.25, 0.27, 0.30), 25: (0.25, 0.27, 0.30), 29: (0.25, 0.27, 0.30), 31: (0.25, 0.27, 0.30), 33: (0.25, 0.27, 0.30),
    **{i: (0.98, 0.95, 0.75) for i in (26, 27, 28, *range(37, 45))},
    35: (0.55, 0.75, 0.95), 45: (0.85, 0.15, 0.12), 46: (0.85, 0.15, 0.12),
}


def write_dae(path, groups, unit=1.0):
    """groups: list of (name, (r,g,b), V[m], F).  Writes a self contained COLLADA file with phong materials + normals."""
    eff, mat, geo, nodes = [], [], [], []
    for gi, (name, col, V, F) in enumerate(groups):
        if len(F) == 0:
            continue
        m = trimesh.Trimesh(V, F, process=True)
        try:
            m = trimesh.graph.smooth_shade(m, angle=np.radians(38))
            N = np.asarray(m.vertex_normals)
        except Exception:
            m = m.copy(); m.unmerge_vertices(); N = np.asarray(m.vertex_normals)
        P, T = np.asarray(m.vertices), np.asarray(m.faces)
        spec = 0.35 if min(col) > 0.5 else 0.15
        eff.append(f'<effect id="e{gi}"><profile_COMMON><technique sid="t"><phong><ambient><color>{col[0]*.6:.4f} {col[1]*.6:.4f} {col[2]*.6:.4f} 1</color></ambient>'
                   f'<diffuse><color>{col[0]:.4f} {col[1]:.4f} {col[2]:.4f} 1</color></diffuse><specular><color>{spec} {spec} {spec} 1</color></specular>'
                   f'<shininess><float>40</float></shininess></phong></technique></profile_COMMON></effect>')
        mat.append(f'<material id="m{gi}" name="{name}"><instance_effect url="#e{gi}"/></material>')
        pos = " ".join(f"{v:.6f}" for v in P.ravel()); nor = " ".join(f"{v:.4f}" for v in N.ravel())
        idx = " ".join(f"{i} {i}" for i in T.ravel())
        geo.append(f'<geometry id="g{gi}" name="{name}"><mesh>'
                   f'<source id="g{gi}p"><float_array id="g{gi}pa" count="{P.size}">{pos}</float_array><technique_common><accessor source="#g{gi}pa" count="{len(P)}" stride="3"><param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/></accessor></technique_common></source>'
                   f'<source id="g{gi}n"><float_array id="g{gi}na" count="{N.size}">{nor}</float_array><technique_common><accessor source="#g{gi}na" count="{len(N)}" stride="3"><param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/></accessor></technique_common></source>'
                   f'<vertices id="g{gi}v"><input semantic="POSITION" source="#g{gi}p"/></vertices>'
                   f'<triangles material="mat" count="{len(T)}"><input semantic="VERTEX" source="#g{gi}v" offset="0"/><input semantic="NORMAL" source="#g{gi}n" offset="1"/><p>{idx}</p></triangles></mesh></geometry>')
        nodes.append(f'<node id="n{gi}" name="{name}"><instance_geometry url="#g{gi}"><bind_material><technique_common><instance_material symbol="mat" target="#m{gi}"/></technique_common></bind_material></instance_geometry></node>')
    xml = ('<?xml version="1.0" encoding="utf-8"?><COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">'
           '<asset><unit name="meter" meter="1"/><up_axis>Z_UP</up_axis></asset>'
           f'<library_effects>{"".join(eff)}</library_effects><library_materials>{"".join(mat)}</library_materials>'
           f'<library_geometries>{"".join(geo)}</library_geometries>'
           f'<library_visual_scenes><visual_scene id="S" name="S">{"".join(nodes)}</visual_scene></library_visual_scenes>'
           '<scene><instance_visual_scene url="#S"/></scene></COLLADA>')
    os.makedirs(os.path.dirname(path), exist_ok=True)
    open(path, "w").write(xml)


def to_ros(V_sw, O_sw, origin_ros=(0, 0, 0)):
    """SolidWorks mm -> ROS m, relative to base origin O_sw, then shifted by -origin_ros (link origin in the base frame)."""
    d = (np.asarray(V_sw) - O_sw) / 1000.0
    P = np.c_[d[:, 0], -d[:, 2], d[:, 1]]
    return P - np.asarray(origin_ros)


def bb(x):
    return np.array(x["bbox"], float)


def merge(items, colfn, O, origin_ros):
    """Group shells by colour, return [(name,col,V,F)]."""
    by = {}
    for x in items:
        if len(x["F"]) == 0:
            continue
        c = colfn(x)
        by.setdefault(c, []).append(x)
    out = []
    for c, xs in by.items():
        Vs, Fs, off = [], [], 0
        for x in xs:
            Vs.append(to_ros(x["V"], O, origin_ros)); Fs.append(x["F"] + off); off += len(x["V"])
        out.append((f"c{len(out)}", c, np.vstack(Vs), np.vstack(Fs)))
    return out


def main(kind, src_pkl):
    it = pickle.load(open(src_pkl, "rb"))
    c1 = [x for x in it if x["comp"] == 1]
    eh = [x for x in it if x["comp"] == 2]
    mn1 = np.min([bb(x)[:3] for x in c1], 0)

    def rel(x):  # bbox of a shell in "body local" mm, SolidWorks axes
        b = bb(x); return b[:3] - mn1, b[3:] - mn1

    used = set()
    links = {}      # name -> dict(origin_sw (mm), items)
    # ---------------- wheels / drums ----------------
    if kind == "wheel":
        tyres = [x for x in c1 if abs(x["area"] - 35379) < 5]
        assert len(tyres) == 4, len(tyres)
        ctr = [(bb(x)[:3] + bb(x)[3:]) / 2 for x in tyres]
        O = np.array([np.mean([c[0] for c in ctr]), ctr[0][1], np.mean([c[2] for c in ctr])])
        names = {}
        for x, c in zip(tyres, ctr):
            fb = "f" if c[0] > O[0] else "r"; lr = "l" if c[2] < O[2] else "r"   # SW +z = robot right
            lr = "r" if c[2] > O[2] else "l"
            names[(fb, lr)] = (x, c)
        for (fb, lr), (x, c) in names.items():
            lo, hi = bb(x)[:3] - 2, bb(x)[3:] + 2
            grp = [y for y in c1 if np.all(bb(y)[:3] >= lo) and np.all(bb(y)[3:] <= hi)]
            for y in grp: used.add(y["idx"])
            links[f"wheel_{fb}{lr}"] = dict(origin_sw=c, items=grp, joint=(fb, lr))
    else:
        cores = [x for x in c1 if abs(x["area"] - 47765) < 5]
        assert len(cores) == 2
        cc = [(bb(x)[:3] + bb(x)[3:]) / 2 for x in cores]
        allc = [x for x in c1 if x["area"] in (47765, 43693, 39929)] or []
        xs0 = min(bb(x)[0] for x in c1 if abs(x["area"] - 47765) < 5); xs1 = max(bb(x)[3] for x in c1 if abs(x["area"] - 39929) < 5)
        O = np.array([(xs0 + xs1) / 2, cc[0][1], (cc[0][2] + cc[1][2]) / 2])
        for c in cc:
            side = "right" if c[2] > O[2] else "left"
            sel = [y for y in c1 if bb(y)[0] >= mn1[0] + 90 and bb(y)[3] <= mn1[0] + 470 and bb(y)[1] >= mn1[1] - 1 and bb(y)[4] <= mn1[1] + 127
                   and bb(y)[2] >= c[2] - 67 and bb(y)[5] <= c[2] + 67]
            for y in sel: used.add(y["idx"])
            links[f"drum_{side}"] = dict(origin_sw=np.array([O[0], c[1], c[2]]), items=sel, joint=side)
    # ---------------- sensors ----------------
    lid = [x for x in c1 if abs(x["area"] - 26672) < 20 or abs(x["area"] - 6699) < 20]
    assert len(lid) == 2, [x["area"] for x in lid]
    lb = np.array([min(bb(x)[0] for x in lid), min(bb(x)[1] for x in lid), min(bb(x)[2] for x in lid)]), np.array([max(bb(x)[3] for x in lid), max(bb(x)[4] for x in lid), max(bb(x)[5] for x in lid)])
    lidar_sw = np.array([(lb[0][0] + lb[1][0]) / 2, lb[0][1] + 0.56 * (lb[1][1] - lb[0][1]), (lb[0][2] + lb[1][2]) / 2])
    ins = [x for x in c1 if abs(x["area"] - 16384) < 20]; assert len(ins) == 1
    ib = bb(ins[0]); insta_sw = np.array([ib[0] + 16.0, (ib[1] + ib[4]) / 2, (ib[2] + ib[5]) / 2])
    # ---------------- Ehle PTZ ----------------
    eb0 = np.min([bb(x)[:3] for x in eh], 0); eb1 = np.max([bb(x)[3:] for x in eh], 0)
    E_sw = np.array([eb0[0], (eb0[1] + eb1[1]) / 2, (eb0[2] + eb1[2]) / 2])   # Ehle local origin (rear face of QCD, centre)
    E_r = to_ros(E_sw[None], O)[0]                                           # in base frame (m)
    # Ehle local axes == ROS axes, so shells can be shifted with the same mapping:
    def e_items(lo_i, hi_i): return [x for x in eh if lo_i <= x["idx"] <= hi_i]
    ptz = {"ptz_rot": (25, 32, 0.076), "ptz_head": (33, 47, 0.148)}
    # ---------------- build base item list ----------------
    base_items = [x for x in c1 if x["idx"] not in used]

    def base_col(x):
        a = x["area"]
        if abs(a - 154291) < 5: return DARK                       # hull tub
        if abs(a - 26672) < 20 or abs(a - 6699) < 20: return (0.18, 0.19, 0.21)   # Mid-360
        if abs(a - 16384) < 20: return (0.12, 0.12, 0.13)         # Insta360
        return ALU
    O_ = O
    out = {"kind": kind, "O_sw": O.tolist(), "lidar": (to_ros(lidar_sw[None], O)[0]).tolist(), "insta": (to_ros(insta_sw[None], O)[0]).tolist(),
           "ehle_origin": E_r.tolist(), "links": {}}
    mdir = os.path.join(PKG, "models", f"cavus_{kind}", "meshes")
    # base = chassis + static Ehle parts (0..24)
    groups = merge(base_items, base_col, O, (0, 0, 0))
    for x in e_items(0, 24):
        pass
    est = e_items(0, 24)
    for c, xs in {}.items(): pass
    # static Ehle shells (coloured per index), shifted into the base frame
    by = {}
    for x in est: by.setdefault(EHLE.get(x["idx"], ALU), []).append(x)
    for c, xs in by.items():
        Vs, Fs, off = [], [], 0
        for x in xs: Vs.append(to_ros(x["V"], O, (0, 0, 0))); Fs.append(x["F"] + off); off += len(x["V"])
        groups.append((f"ehle{len(groups)}", c, np.vstack(Vs), np.vstack(Fs)))
    write_dae(os.path.join(mdir, "base.dae"), groups)
    # base size (for collision boxes) from the lower hull shells
    lo_hull = [x for x in base_items if (bb(x)[4] - mn1[1]) < 215]   # everything below the top sensors
    def box_of(xs):
        a = np.min([bb(x)[:3] for x in xs], 0); b = np.max([bb(x)[3:] for x in xs], 0); return a, b
    # link meshes
    for name, d in links.items():
        org = to_ros(np.asarray(d["origin_sw"])[None], O)[0]
        cols = (lambda x: (0.07, 0.07, 0.08)) if True else None
        def col(x, name=name):
            a = x["area"]
            if name.startswith("wheel"):
                return (0.07, 0.07, 0.08) if abs(a - 35379) < 5 else ORANGE
            return (0.07, 0.07, 0.08) if abs(a - 27912) < 5 else ORANGE   # drum flights black, drum core orange
        write_dae(os.path.join(mdir, f"{name}.dae"), merge(d["items"], col, O, org))
        out["links"][name] = dict(origin=org.tolist(), joint=d["joint"])
    for name, (i0, i1, xo) in ptz.items():
        org = E_r + np.array([xo, 0, 0])
        xs = e_items(i0, i1); by = {}
        for x in xs: by.setdefault(EHLE.get(x["idx"], ALU), []).append(x)
        groups = []
        for c, ys in by.items():
            Vs, Fs, off = [], [], 0
            for x in ys: Vs.append(to_ros(x["V"], O, org)); Fs.append(x["F"] + off); off += len(x["V"])
            groups.append((f"p{len(groups)}", c, np.vstack(Vs), np.vstack(Fs)))
        write_dae(os.path.join(mdir, f"{name}.dae"), groups)
        out["links"][name] = dict(origin=org.tolist())
    # overall + hull boxes in base frame (m)
    allb = np.min([bb(x)[:3] for x in c1], 0), np.max([bb(x)[3:] for x in c1], 0)
    out["body_bbox"] = [to_ros(np.array([allb[0], allb[1]]), O).min(0).tolist(), to_ros(np.array([allb[0], allb[1]]), O).max(0).tolist()]
    tub = [x for x in c1 if abs(x["area"] - 154291) < 5][0]
    tb = np.array([tub["bbox"][:3], tub["bbox"][3:]]); tr = to_ros(tb, O)
    out["tub_box"] = [tr.min(0).tolist(), tr.max(0).tolist()]
    sole = [x for x in c1 if abs(x["area"] - 82160) < 5]
    sb = np.array([sole[0]["bbox"][:3], sole[0]["bbox"][3:]]); sr = to_ros(sb, O); out["lid_box"] = [sr.min(0).tolist(), sr.max(0).tolist()]
    hull = [x for x in c1 if x["area"] > 170000][0]
    hb = np.array([hull["bbox"][:3], hull["bbox"][3:]]); hr = to_ros(hb, O); out["sole_box"] = [hr.min(0).tolist(), hr.max(0).tolist()]
    # wheel geometry
    if kind == "wheel":
        t = tyres[0]; tbb = bb(t)
        out["wheel_radius"] = float((tbb[4] - tbb[1]) / 2000.0); out["wheel_width"] = float((tbb[5] - tbb[2]) / 1000.0)
    else:
        cflt = [x for x in c1 if abs(x["area"] - 27912) < 5][0]; fb = bb(cflt)
        out["drum_radius"] = float(max(fb[4] - fb[1], fb[5] - fb[2]) / 2000.0); out["drum_length"] = float((fb[3] - fb[0]) / 1000.0)
    json.dump(out, open(os.path.join(PKG, "tools", f"{kind}_layout.json"), "w"), indent=1)
    print(kind, "links", list(links), "base O", O.round(1), "lidar", np.round(out["lidar"], 3), "insta", np.round(out["insta"], 3), "ehle", np.round(E_r, 3))
    print("  tub", np.round(out["tub_box"], 3).tolist(), "\n  sole/hull", np.round(out["sole_box"], 3).tolist(), "\n  body", np.round(out["body_bbox"], 3).tolist())


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
